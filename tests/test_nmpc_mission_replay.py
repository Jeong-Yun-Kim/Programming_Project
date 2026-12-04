"""Admission and replay use different evidence, including when archives move hosts."""

import csv
import hashlib
import os
from pathlib import Path
import shutil
import subprocess
import sys

import pytest
import yaml

ROOT = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(ROOT / 'scripts'), str(ROOT / 'ros2_ws/src/project_support')]
from analyze_context_adaptive_nmpc import cusp_beta_evidence, main  # noqa: E402,I100
from run_context_adaptive_nmpc import (  # noqa: E402
    live_proof, require_shadow_proof, shadow_evidence_hashes,
)


def report(folder, filename='summary.yaml'):
    return yaml.safe_load((folder / filename).read_text())


def test_cusp_context_distinguishes_missing_and_zero():
    path = [{'from_segment': i} for i in range(3)]
    rows = [
        {'segment_id': i, 'phase': 'FOLLOW', 'distance_to_cusp': '.1', 'alpha': '1', 'beta': '0'}
        for i in range(3)]
    for included, expected in ((rows, 0.0), (rows[:2], None), ([], None)):
        groups, peaks, maximum = cusp_beta_evidence(included, path)
        assert maximum == expected
        assert peaks[2] == expected
        assert bool(groups[2]) == (expected is not None)
    for invalid in ('nan', 'inf', '-.2'):
        with pytest.raises(ValueError):
            cusp_beta_evidence([dict(rows[0], distance_to_cusp=invalid)], path)
    assert cusp_beta_evidence([*rows[:2], dict(rows[2], beta='nan')], path)[2] is None
    assert cusp_beta_evidence([*rows, dict(rows[2], beta='-0.1')], path)[2] is None
    assert cusp_beta_evidence([*rows[:2], dict(rows[2], phase='SUPERVISOR_HOLD')], path)[2] is None


def test_live_shadow_requires_matching_stage_source_mode_and_live_origin(tmp_path):
    path = tmp_path / 'summary.yaml'
    proof = {'status': 'PASS', 'stage': 'shadow', 'source_identity': 'full-id',
             'evidence_kind': 'live', 'adaptive_shadow': True, 'weight_mode': 'fixed'}
    path.write_text(yaml.safe_dump(proof))
    assert live_proof(path, 'full-id', 'shadow')
    for change in ({'status': 'FAILED'}, {'stage': 'mission'}, {'source_identity': 'old'},
                   {'evidence_kind': 'historical_replay'}, {'evidence_kind': None},
                   {'adaptive_shadow': False}, {'weight_mode': 'adaptive'}):
        path.write_text(yaml.safe_dump(dict(proof, **change)))
        assert not live_proof(path, 'full-id', 'shadow')


def test_replay_preserves_missing_top_level_and_refuses_overwrite(tmp_path):
    raw = tmp_path / 'recording'
    raw.mkdir()
    (raw / 'request.json').write_text('{"stage":"mission","weight_mode":"adaptive"}')
    out = tmp_path / 'review'
    assert main(['--context-run', str(raw), '--output', str(out)]) == 2
    assert report(out)['status'] == 'INCOMPLETE'
    assert report(out)['evidence_kind'] == 'historical_replay'
    original = (out / 'summary.yaml').read_bytes()
    for bad in (out, raw, raw / 'nested'):
        with pytest.raises(SystemExit):
            main(['--context-run', str(raw), '--output', str(bad)])
    assert (out / 'summary.yaml').read_bytes() == original
    assert not (raw / 'nested').exists()


def test_shadow_admission_needs_observer_and_strict_audit(tmp_path):
    run = tmp_path / 'shadow/run'
    audit = run / 'strict_audit'
    audit.mkdir(parents=True)
    checks = dict.fromkeys((
        'strict_full_acceptance', 'requested_controller', 'expected_cusp_observations',
        'beta_zero_at_observed_cusps', 'road_context_matches_solves',
        'parking_context_matches_solves',
    ), True)
    proof = {'status': 'PASS', 'stage': 'shadow', 'source_identity': 'full-id',
             'evidence_kind': 'live', 'adaptive_shadow': True, 'weight_mode': 'fixed',
             'checks': checks}
    (run / 'summary.yaml').write_text(yaml.safe_dump(proof))
    for file in ('ownership_observer.jsonl', 'handoff_events.jsonl', 'full_directory.txt',
                 'request.json', 'context.csv', 'solver.csv'):
        (run / file).write_text('recording')
    with pytest.raises(RuntimeError, match='shadow'):
        require_shadow_proof(tmp_path, 'full-id')
    (audit / 'acceptance.yaml').write_text('status: PASS\nevidence_kind: live\n')
    proof['evidence_sha256'] = shadow_evidence_hashes(run)
    (run / 'summary.yaml').write_text(yaml.safe_dump(proof))
    assert require_shadow_proof(tmp_path, 'full-id') == run / 'summary.yaml'
    (run / 'handoff_events.jsonl').write_text('changed recording')
    with pytest.raises(RuntimeError, match='shadow'):
        require_shadow_proof(tmp_path, 'full-id')


def test_replay_binds_observer_to_road_and_main(tmp_path):
    context, road, mission, out = (tmp_path / name for name in ('context', 'road', 'main', 'out'))
    for d in (context, road, mission):
        d.mkdir()
    (context / 'summary.yaml').write_text('status: PASS\n')
    (context / 'full_directory.txt').write_text('/previous/machine/other-road')
    argv = ['--context-run', str(context), '--road-run', str(road), '--main-run', str(mission)]
    assert main(argv + ['--output', str(out)]) == 2
    assert 'run IDs differ' in report(out)['error']
    (context / 'full_directory.txt').write_text('/previous/machine/road')
    (road / 'validation.yaml').write_text('stage: FULL\nmain_directories: [/archive/other-main]')
    assert main(argv + ['--output', str(tmp_path / 'second')]) == 2
    assert 'supplied Main' in report(tmp_path / 'second')['error']
    (road / 'validation.yaml').write_text('stage: FULL\nstatus: PASS\nmain_directories: [main]')
    (context / 'summary.yaml').write_text('status: PASS\nchecks: {strict_full_acceptance: false}')
    assert main(argv + ['--output', str(tmp_path / 'contradictory')]) == 2
    assert 'Original PASS' in report(tmp_path / 'contradictory')['reason']


def test_failure_survives_missing_child_link_and_running_verdict(tmp_path):
    context, road, mission = (tmp_path / name for name in ('context', 'road', 'main'))
    for folder in (context, road, mission):
        folder.mkdir()
    args = ['--context-run', str(context), '--road-run', str(road), '--main-run', str(mission)]
    failure = context / 'failure.yaml'
    failure.write_text('status: FAILED\nerror: observer exited\n')
    assert main(args + ['--output', str(tmp_path / 'lost')]) == 2
    failed = report(tmp_path / 'lost')
    assert failed['status'] == 'FAILED'
    assert failed['original_failure']['error'] == 'observer exited'
    assert 'Cannot link' in failed['error']
    failure.unlink()
    (context / 'full_directory.txt').write_text(str(road))
    (road / 'validation.yaml').write_text('stage: FULL\nstatus: RUNNING\nmain_directories: [main]')
    assert main(args + ['--output', str(tmp_path / 'cut')]) == 2
    assert report(tmp_path / 'cut')['status'] == 'INCOMPLETE'


def test_relocated_road_receipt_detects_changed_calibration(tmp_path):
    from nmpc_mission_audit import road_source_receipt

    snapshots = tmp_path / 'source/configs'
    snapshots.mkdir(parents=True)
    calibration = snapshots / 'nmpc_steering_map.csv'
    calibration.write_bytes(b'angle,steer\n')
    recorded = {
        '/former/project/configs/nmpc_steering_map.csv': hashlib.sha256(
            calibration.read_bytes()).hexdigest(),
        '/former/project/scripts/run_nmpc_active.py': '0' * 64,
    }
    metadata = {'source_sha256': recorded}
    (tmp_path / 'metadata.yaml').write_text(yaml.safe_dump(metadata))
    before = road_source_receipt(tmp_path, {'metadata': metadata}, replay=True)
    assert not before['problems'] and before['absent_python'] == ['scripts/run_nmpc_active.py']
    calibration.write_bytes(b'changed')
    assert road_source_receipt(tmp_path, {'metadata': metadata}, replay=True)['problems']


def test_observer_start_failure_prevents_mission_launch(tmp_path, monkeypatch):
    import run_context_adaptive_nmpc as runner

    monkeypatch.setattr(runner, 'latest_proof', lambda stage: tmp_path / 'prerequisite')
    monkeypatch.setattr(runner, 'source_identity', lambda root, scope: 'full-id')
    launches = []
    popen = subprocess.Popen

    def start(args, **kwargs):
        launches.append(args)
        assert args[1:] == [str(runner.OBSERVER), str(tmp_path)]
        return popen([sys.executable, '-c', 'raise SystemExit(3)'], **kwargs)

    monkeypatch.setattr(runner.subprocess, 'Popen', start)
    with pytest.raises(RuntimeError, match='observer failed to start'):
        runner.full_mission(tmp_path, 'fixed', True, tmp_path)
    assert len(launches) == 1 and (tmp_path / 'stop_observer').is_file()


def test_observer_loss_interrupts_child_and_preserves_id(tmp_path, monkeypatch):
    import signal
    import run_context_adaptive_nmpc as runner
    from unittest.mock import Mock

    run = tmp_path / 'context'
    run.mkdir()
    full = tmp_path / 'results/nmpc_active/FULL/child'
    monkeypatch.setattr(runner, 'ROOT', tmp_path)
    monkeypatch.setattr(runner, 'latest_proof', lambda stage: tmp_path / 'prerequisite')
    monkeypatch.setattr(runner, 'source_identity', lambda root, scope: 'full-id')
    observer = Mock(returncode=7)
    observer.poll.return_value = 7
    child = Mock(returncode=2)
    child.poll.side_effect = [None, 2]
    child.wait.return_value = 2

    def start(command, **kwargs):
        if command[0] == sys.executable:
            (run / 'ownership_observer.jsonl').write_text('{}\n')
            return observer
        print('ACTIVE EVIDENCE', full, file=kwargs['stdout'], flush=True)
        return child

    monkeypatch.setattr(runner.subprocess, 'Popen', start)
    with pytest.raises(RuntimeError, match='observer exited with 7'):
        runner.full_mission(run, 'fixed', True, tmp_path)
    child.send_signal.assert_called_once_with(signal.SIGINT)
    assert (run / 'full_directory.txt').read_text().strip() == str(full)


def test_direct_adaptive_full_checks_shadow_before_vehicle_import(tmp_path, monkeypatch, capsys):
    import nmpc_source_identity
    import run_nmpc_active

    monkeypatch.setenv('NMPC_CONTEXT_RESULTS', str(tmp_path))
    monkeypatch.setattr(nmpc_source_identity, 'source_identity', lambda root, scope: 'v2-' + scope)
    monkeypatch.setattr(run_nmpc_active, 'road_predecessor', lambda *args: tmp_path / 'road-E')
    monkeypatch.setitem(sys.modules, 'carla', None)
    monkeypatch.setattr(sys, 'argv', ['runner', '--stage', 'FULL', '--weight-mode', 'adaptive'])
    with pytest.raises((SystemExit, RuntimeError)) as rejected:
        run_nmpc_active.main()
    assert 'shadow' in (str(rejected.value) + capsys.readouterr().err).lower()


ARCHIVES = Path(os.environ.get('NMPC_TEST_RESULTS', ROOT / 'results')).resolve()
ACCEPTED = ARCHIVES / 'context_adaptive_nmpc/full_mission/20261110T185638_417295Z'
SHADOW = ARCHIVES / 'context_adaptive_nmpc/shadow/20261110T185129_942594Z'


def hashes(directory):
    return {p.relative_to(directory): hashlib.sha256(p.read_bytes()).hexdigest()
            for p in directory.rglob('*') if p.is_file()}


@pytest.mark.parametrize('accepted', [ACCEPTED, SHADOW], ids=['adaptive', 'shadow'])
def test_accepted_run_relocated_without_archived_python(tmp_path, accepted):
    """Run the normal CLI from another source checkout and a data-only input tree."""
    if not (accepted / 'summary.yaml').is_file():
        pytest.skip('mount the Nov 2026 evidence archive')
    project = tmp_path / 'relocated-project'
    for relative in ('scripts', 'ros2_ws/src/project_support/project_support'):
        shutil.copytree(ROOT / relative, project / relative,
                        ignore=shutil.ignore_patterns('__pycache__'))
    original = report(accepted)
    dirs = [accepted, ARCHIVES / 'nmpc_active/FULL' / Path(original['full']).name,
            ARCHIVES / 'main_full_mission' / Path(original['main']).name]
    data = tmp_path / 'data'
    context, road, mission = [data / str(i) / old.name for i, old in enumerate(dirs)]
    for old, new in zip(dirs, (context, road, mission)):
        shutil.copytree(old, new, ignore=shutil.ignore_patterns('*.py', '*.pyc', '__pycache__'))
    assert not (project / 'results').exists() and not list(data.rglob('*.py'))
    before = hashes(data)
    out = tmp_path / 'review'
    # Remove directory write access as well as file write access during replay.
    modes = {p: p.stat().st_mode for p in (data, *data.rglob('*'))}
    try:
        for path, mode in modes.items():
            path.chmod(mode & ~0o222)
        proc = subprocess.run(
            [sys.executable, str(project / 'scripts/analyze_context_adaptive_nmpc.py'),
             '--context-run', str(context), '--road-run', str(road),
             '--main-run', str(mission), '--output', str(out)],
            cwd=tmp_path, capture_output=True, text=True, timeout=120,
        )
    finally:
        for path, mode in modes.items():
            path.chmod(mode)
    assert hashes(data) == before
    assert proc.returncode == 0, (proc.stderr, report(out))
    reviewed = report(out)
    assert reviewed['status'] == 'PASS' and reviewed['evidence_kind'] == 'historical_replay'
    assert reviewed['source_verification']['parking_absent_python_count'] > 0
    assert reviewed['source_verification']['road_receipt_valid'] is True
    assert reviewed['source_verification']['road_absent_python_count'] > 0
    strict = report(out / 'strict_audit', 'acceptance.yaml')
    receipt = strict['parking']['source_receipt']
    assert receipt['verified_files'] > 0 and receipt['absent_python']
    assert all(name.endswith('.py') for name in receipt['absent_python'])
    for key in ('road_tracking', 'parking_tracking', 'final_parking', 'actual_solver',
                'evaluated_solver', 'alpha_observed'):
        assert reviewed[key] == original[key], key
    for key in ('context_counts', 'command_comfort'):
        for field, value in original.get(key, {}).items():
            assert reviewed[key][field] == value, (key, field)
    assert reviewed['beta_observed']['cusp_by_segment'] == {0: 0.0, 1: 0.0, 2: 0.0}
    for key, value in original['beta_observed'].items():
        assert reviewed['beta_observed'][key] == value
    assert all(reviewed['checks'].values())
    if accepted == ACCEPTED:
        # Remove only the near-cusp observations from the disposable relocated context stream.
        context_csv, = (mission / 'parking').glob('*/context.csv')
        with context_csv.open() as stream:
            rows = list(csv.DictReader(stream))
        for row in rows:
            distance = row['distance_to_cusp']
            if row['segment_id'] == '1' and distance and float(distance) < 0.3:
                row['distance_to_cusp'] = ''
        with context_csv.open('w', newline='') as stream:
            writer = csv.DictWriter(stream, rows[0].keys())
            writer.writeheader()
            writer.writerows(rows)
        rejected = tmp_path / 'missing-cusp'
        assert main(['--context-run', str(context), '--road-run', str(road),
                     '--main-run', str(mission), '--output', str(rejected)]) == 2
        missing = report(rejected)
        assert missing['original_status'] == 'PASS' and missing['status'] == 'FAILED'
        assert missing['beta_observed']['cusp_by_segment'] == {0: 0.0, 1: None, 2: 0.0}
        assert missing['beta_observed']['cusp_maximum'] is None


@pytest.mark.skipif(not (ACCEPTED / 'summary.yaml').exists(),
                    reason='mount the Nov 2026 evidence archive')
def test_archived_stale_lease_and_interrupted_verdicts(tmp_path):
    from analyze_nmpc_parking import main as parking_replay

    base = ARCHIVES / 'context_adaptive_nmpc/full_mission'
    stale = base / '20261111T125505_395977Z'
    road = ARCHIVES / 'nmpc_active/FULL/20261111T125507_474167Z'
    mission = ARCHIVES / 'main_full_mission/mission_20261111T125516_341566Z'
    assert main(['--context-run', str(stale), '--road-run', str(road), '--main-run', str(mission),
                 '--output', str(tmp_path / 'stale')]) == 2
    reviewed = report(tmp_path / 'stale')
    assert reviewed['status'] == 'FAILED' and reviewed['road_failure'] == 'STALE_STATE'
    assert 'STALE_STATE' in reviewed['road_failure_observations']['reasons']
    interrupted = base / '20261111T143235_304498Z'
    assert main(['--context-run', str(interrupted), '--output', str(tmp_path / 'cut')]) == 2
    assert report(tmp_path / 'cut')['status'] == 'INCOMPLETE'
    stage = ARCHIVES / 'nmpc_parking/active_segment0/20261110T183638_542807Z'
    assert parking_replay([str(stage), '--stage', 'active_segment0',
                           '--output', str(tmp_path / 'lease')]) == 2
    audit = report(tmp_path / 'lease')['audit']
    assert report(stage, 'validation.yaml')['checks']['lease_fault_zero'] is False
    assert audit['status'] == 'FAILED' and audit['checks']['lease_fault_zero'] is False
    rejected = ARCHIVES / 'nmpc_parking/shadow/20261109T131237_616487Z'
    assert parking_replay([str(rejected), '--stage', 'shadow',
                           '--output', str(tmp_path / 'rejected')]) == 2
    verdict = report(tmp_path / 'rejected')
    assert verdict['original_status'] == verdict['status'] == 'FAILED'
    assert verdict['recomputed_status'] == 'PASS'
    assert verdict['original_failed_checks'] == ['current_source']


def test_parking_stage_without_terminal_validation_is_incomplete(tmp_path):
    from analyze_nmpc_parking import main as parking_replay

    stage = tmp_path / 'stage'
    stage.mkdir()
    assert parking_replay([str(stage), '--stage', 'shadow',
                           '--output', str(tmp_path / 'review')]) == 2
    assert report(tmp_path / 'review')['status'] == 'INCOMPLETE'


def test_parking_metrics_default_output_stays_outside_run(tmp_path, monkeypatch):
    import analyze_nmpc_parking as parking

    archived = tmp_path / 'archive/run'
    archived.mkdir(parents=True)
    monkeypatch.setattr(parking, 'ROOT', tmp_path / 'checkout')
    monkeypatch.setattr(parking, 'metrics', lambda source: {'source': str(source)})
    assert parking.main([str(archived)]) == 0
    assert not list(archived.iterdir())
    result, = (parking.ROOT / 'results/nmpc_parking/analysis').glob('*/metrics.yaml')
    assert report(result.parent, result.name)['source'] == str(archived)
