"""Versioned stage-scoped source identity, snapshots and live admission chains."""

import ast
import hashlib
import json
from pathlib import Path
import shutil
import sys

import pytest
import yaml

ROOT = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(ROOT / 'scripts'), str(ROOT / 'ros2_ws/src/project_support')]
pytest.importorskip('ament_index_python', reason='source ROS 2 (ament index) first')
from nmpc_parking_validation import require_prerequisite  # noqa: E402,I100
import nmpc_source_identity as identity  # noqa: E402

PKG = 'ros2_ws/src/project_support/project_support/'
OVERLAY = 'build/main_planner_overlay/current/install/'
PLANNER = ['planner_overlay/' + n + '/lib/lib' + n + '.so' for n in (
    'autoware_motion_velocity_out_of_lane_module',
    'autoware_motion_velocity_road_user_stop_module')]
SHARE = 'share/autoware_carla_interface/'
PYTHON = 'local/lib/python3.10/dist-packages/autoware_carla_interface/'


def labels(scope):
    return {label for label, _ in identity.source_inputs(ROOT, scope)}


@pytest.fixture
def fake(tmp_path, monkeypatch):
    """Copy of every scoped repository input and a fake ament interface prefix."""
    prefix = tmp_path / 'prefix'
    (prefix / 'share/ament_index/resource_index/packages').mkdir(parents=True)
    (prefix / 'share/ament_index/resource_index/packages/autoware_carla_interface').touch()
    for relative in ('accel_map.csv', 'brake_map.csv', 'steer_map.csv', 'package.xml',
                     'launch/autoware_carla_interface.launch.xml',
                     'config/raw_vehicle_cmd_converter.param.yaml',
                     'config/sensor_mapping.yaml'):
        path = prefix / SHARE / relative
        path.parent.mkdir(parents=True, exist_ok=True)
        path.write_text(relative + '\n')
    for relative in identity._INTERFACE_PYTHON + ('multi_camera_combiner_node.py',):
        path = prefix / PYTHON / relative
        path.parent.mkdir(parents=True, exist_ok=True)
        path.write_text('# ' + relative + '\n')
    monkeypatch.setenv('AMENT_PREFIX_PATH', str(prefix))
    root = tmp_path / 'root'
    for label, path in identity.source_inputs(ROOT, 'full'):
        if not label.startswith(identity.INSTALLED_PREFIX):
            target = root / path.relative_to(ROOT)
            target.parent.mkdir(parents=True, exist_ok=True)
            if path.stat().st_size > 1_000_000:   # large map/library: stand-in bytes
                target.write_text('stand-in for ' + label + '\n')
            else:
                shutil.copyfile(path, target)
    manifest = root / 'build/main_planner_overlay/current/manifest.json'
    manifest.write_text(json.dumps({'commands': ['/abs/a'], 'built': '2026-10-25T16:22'}))
    return root, prefix


def all_identities(root):
    return {scope: identity.source_identity(root, scope) for scope in identity.SCOPES}


def test_identity_is_versioned_scoped_and_real_inputs_resolve():
    values = all_identities(ROOT)
    for scope, value in values.items():
        assert value.startswith('nmpc-source-v2:' + scope + ':sha256:')
        assert identity.is_identity(value, scope)
        assert not identity.is_identity(value, ({'road', 'parking', 'full'} - {scope}).pop())
    assert len(set(values.values())) == 3
    assert not identity.is_identity(values['parking'].split(':')[-1])  # legacy bare digest
    assert labels('road') | labels('parking') <= labels('full')
    analysis = {'scripts/' + n for n in (
        'analyze_context_adaptive_nmpc.py', 'nmpc_mission_audit.py', 'observe_nmpc_handoff.py',
        'run_context_adaptive_nmpc.py')}
    assert analysis <= labels('full') and not analysis & (labels('road') | labels('parking'))
    installed = 'ament/autoware_carla_interface/' + SHARE
    for required in (installed + 'accel_map.csv', installed + 'brake_map.csv'):
        assert required in labels('parking') and required in labels('road')
    assert any(label.endswith('/carla_ros.py') for label in labels('parking'))
    assert {'configs/nmpc_actuator.yaml', 'configs/nmpc_steering_map.csv',
            'configs/generated/traffic_signals/Town05/lanelet2_map.osm',
            'configs/generated/traffic_signals/Town05/map_projector_info.yaml',
            PKG + 'nmpc_road_gate.py', PKG + 'nmpc_active_node.py', *PLANNER} <= labels('road')
    assert not any('manifest.json' in label or label.endswith('.pcd')
                   for label in labels('full'))
    assert 'scripts/analyze_nmpc_active.py' in labels('full') - labels('road')
    road_only = {PKG + 'nmpc_active_node.py', 'scripts/run_nmpc_active.py'}
    assert road_only.isdisjoint(labels('parking'))
    assert {PKG + 'parking_control.py', 'scripts/nmpc_parking_validation.py'}.isdisjoint(
        labels('road'))
    for scope in identity.SCOPES:
        unrelated = ('docs/', 'tests/', 'results/')
        assert not any(label.startswith(unrelated) for label in labels(scope))
        assert not any('multi_camera_combiner' in label for label in labels(scope))
    with pytest.raises(ValueError):
        identity.source_identity(ROOT, 'stock')


def local_imports(path, skip=()):
    """Project-local modules imported by one file (scripts or project_support)."""
    found = set()
    tree = ast.parse(path.read_text())
    skipped = {id(n) for f in ast.walk(tree)
               if isinstance(f, ast.FunctionDef) and f.name in skip for n in ast.walk(f)}
    for node in ast.walk(tree):
        if id(node) in skipped:
            continue
        names = []
        if isinstance(node, ast.Import):
            names = [a.name for a in node.names]
        elif isinstance(node, ast.ImportFrom) and node.module:
            base = node.module
            if node.level:
                nested = path.parent.name == 'nmpc'
                base = ('project_support.nmpc.' if nested else 'project_support.') + node.module
            names = [base] + [base + '.' + a.name for a in node.names]
        for name in names:
            if name.startswith('project_support'):
                candidate = ROOT / 'ros2_ws/src/project_support' / Path(*name.split('.'))
                for option in (candidate.with_suffix('.py'), candidate / '__init__.py'):
                    if option.is_file():
                        found.add(option)
            elif (ROOT / 'scripts' / (name.split('.')[0] + '.py')).is_file():
                found.add(ROOT / 'scripts' / (name.split('.')[0] + '.py'))
    return found


ENTRY = {
    'parking': ['scripts/run_nmpc_parking.py', 'scripts/run_parking.py',
                'scripts/nmpc_parking_runtime.py', 'scripts/nmpc_parking_validation.py'],
    'road': ['scripts/run_nmpc_active.py', 'scripts/main_full_mission.py',
             PKG + 'nmpc_active_node.py', PKG + 'nmpc_road_gate.py', PKG + 'baseline_manager.py',
             PKG + 'carla_traffic_light_test_controller.py'],
    'full': ['scripts/run_context_adaptive_nmpc.py', 'scripts/analyze_context_adaptive_nmpc.py',
             'scripts/nmpc_mission_audit.py', 'scripts/observe_nmpc_handoff.py'],
}


# Adaptive-only admission imports, exempt from the scope that never runs them.
ADAPTIVE_ONLY = {'scripts/run_nmpc_active.py': (('adaptive_admission',), ('road',)),
                 'scripts/run_parking.py': (('adaptive_handoff_admission',), ('parking',))}


@pytest.mark.parametrize('scope', identity.SCOPES)
def test_scope_covers_every_transitively_imported_project_module(scope):
    entries = ENTRY[scope] + (ENTRY['road'] + ENTRY['parking'] if scope == 'full' else [])
    starts = [ROOT / p for p in entries]
    seen, stack = set(), list(starts)
    while stack:
        path = stack.pop()
        if path not in seen:
            seen.add(path)
            # The only exemptions: adaptive admission runs solely in road stages
            # that record the full scope (see test_adaptive_stages_record_full)
            # and in the integrated handoff, admitted by the full identity.
            functions, scopes = ADAPTIVE_ONLY.get(str(path.relative_to(ROOT)), ((), ()))
            skip = functions if scope in scopes else ()
            stack += local_imports(path, skip)
    missing = {str(p.relative_to(ROOT)) for p in seen} - labels(scope)
    assert not missing, 'Add new runtime imports to the source manifest: ' + str(sorted(missing))


def test_every_nmpc_module_is_classified():
    nmpc = {str(p.relative_to(ROOT)) for p in (ROOT / PKG / 'nmpc').glob('*.py')}
    assert nmpc <= labels('road') | labels('parking')


@pytest.mark.parametrize('relative,changed', [
    (PKG + 'nmpc_active_node.py', {'road', 'full'}),                 # road node
    (PKG + 'nmpc_road_gate.py', {'road', 'full'}),                   # gate
    ('ros2_ws/src/project_support/launch/baseline.launch.py', {'road', 'full'}),
    ('scripts/main_full_mission.py', {'road', 'full'}),              # manager
    ('scripts/main_mission_planner.py', {'road', 'parking', 'full'}),  # identity dependency
    (OVERLAY + PLANNER[0][len('planner_overlay/'):], {'road', 'full'}),   # loaded planner .so
    (OVERLAY + PLANNER[1][len('planner_overlay/'):], {'road', 'full'}),
    ('build/main_planner_overlay/current/manifest.json', set()),       # rebuild timestamps
    ('configs/generated/traffic_signals/Town05/lanelet2_map.osm', {'road', 'full'}),
    ('configs/generated/traffic_signals/Town05/map_projector_info.yaml', {'road', 'full'}),
    ('scripts/analyze_nmpc_active.py', {'full'}),
    ('configs/nmpc_actuator.yaml', {'road', 'full'}),                # calibration
    ('configs/nmpc_steering_map.csv', {'road', 'full'}),
    (PKG + 'parking_control.py', {'parking', 'full'}),               # supervisor
    (PKG + 'nmpc/parking_gate.py', {'parking', 'full'}),
    ('scripts/nmpc_parking_validation.py', {'parking', 'full'}),     # validation logic
    ('scripts/run_nmpc_parking.sh', {'parking', 'full'}),
    ('configs/parking/reverse_candidate_0136.yaml', {'parking', 'full'}),
    (PKG + 'nmpc/solver.py', {'road', 'parking', 'full'}),           # shared core
    ('configs/nmpc_shadow.yaml', {'road', 'parking', 'full'}),
    ('scripts/nmpc_source_identity.py', {'road', 'parking', 'full'}),
    ('scripts/nmpc_mission_audit.py', {'full'}),                     # analysis/observer
    ('scripts/observe_nmpc_handoff.py', {'full'}),
    ('scripts/run_context_adaptive_nmpc.py', {'full'}),
])
def test_source_mutation_invalidates_exactly_its_scopes(fake, relative, changed):
    root, _ = fake
    before = all_identities(root)
    with (root / relative).open('ab') as stream:
        stream.write(b'\n# mutation\n')
    after = all_identities(root)
    assert {s for s in identity.SCOPES if before[s] != after[s]} == changed


@pytest.mark.parametrize('relative,changed', [
    (SHARE + 'accel_map.csv', {'road', 'parking', 'full'}),
    (SHARE + 'brake_map.csv', {'road', 'parking', 'full'}),
    (PYTHON + 'carla_ros.py', {'road', 'parking', 'full'}),          # reset/ownership underlay
    (PYTHON + 'modules/carla_wrapper.py', {'road', 'parking', 'full'}),
    (SHARE + 'steer_map.csv', {'road', 'full'}),
    (SHARE + 'launch/autoware_carla_interface.launch.xml', {'road', 'full'}),
    (SHARE + 'config/raw_vehicle_cmd_converter.param.yaml', {'road', 'full'}),
    (SHARE + 'config/sensor_mapping.yaml', set()),                   # unrelated installed
    (PYTHON + 'multi_camera_combiner_node.py', set()),
])
def test_installed_dependency_mutation(fake, relative, changed):
    root, prefix = fake
    before = all_identities(root)
    with (prefix / relative).open('ab') as stream:
        stream.write(b'0\n')
    after = all_identities(root)
    assert {s for s in identity.SCOPES if before[s] != after[s]} == changed


def test_unrelated_repository_files_do_not_change_identity(fake):
    root, _ = fake
    before = all_identities(root)
    for relative in ('docs/nmpc_parking_control.md', 'tests/test_nmpc_parking.py',
                     'results/nmpc_parking/x/validation.yaml', 'scripts/analyze_nmpc_shadow.py',
                     PKG + 'demo_hud.py'):
        (root / relative).parent.mkdir(parents=True, exist_ok=True)
        (root / relative).write_text('changed\n')
    assert all_identities(root) == before


@pytest.mark.parametrize('missing', ['repository', 'installed', 'ament'])
def test_missing_inputs_fail_closed(fake, monkeypatch, missing):
    root, prefix = fake
    if missing == 'repository':
        (root / 'configs/nmpc_shadow.yaml').unlink()
    elif missing == 'installed':
        (prefix / SHARE / 'brake_map.csv').unlink()
    else:
        monkeypatch.setenv('AMENT_PREFIX_PATH', str(root))  # no interface package indexed
    for scope in identity.SCOPES:
        with pytest.raises(RuntimeError):
            identity.source_identity(root, scope)


def test_interface_share_is_resolved_through_ament_only(fake):
    _, prefix = fake
    assert identity.interface_share() == prefix / 'share/autoware_carla_interface'


def test_snapshot_round_trip_and_strict_verification(fake, tmp_path):
    root, _ = fake
    receipt = identity.write_snapshot(root, 'parking', tmp_path / 'snap')
    assert receipt == identity.source_manifest(root, 'parking')
    assert identity.identity_from_manifest('parking', receipt) == identity.source_identity(
        root, 'parking')
    clean = identity.verify_snapshot(tmp_path / 'snap', receipt)
    assert clean['problems'] == [] and clean['verified'] == len(receipt)
    with pytest.raises(FileExistsError):
        identity.write_snapshot(root, 'parking', tmp_path / 'snap')  # never overwrite evidence

    def problems(mutate, **kwargs):
        copy = tmp_path / ('copy' + str(len(list(tmp_path.iterdir()))))
        shutil.copytree(tmp_path / 'snap', copy)
        changed = dict(receipt)
        mutate(copy, changed)
        return identity.verify_snapshot(copy, changed, **kwargs)

    py = 'scripts/nmpc_parking_lease.py'
    data = 'configs/nmpc_shadow.yaml'
    assert problems(lambda d, r: (d / py).write_text('x'))['problems']          # tampered
    assert problems(lambda d, r: (d / 'extra.py').write_text('x'))['problems']  # unrecorded
    assert problems(lambda d, r: (d / py).unlink())['problems']                 # missing (live)
    assert problems(lambda d, r: r.update({'../escape': '0' * 64}))['problems']
    assert problems(lambda d, r: r.update({data: 'not-a-hash'}))['problems']
    stripped = problems(lambda d, r: (d / py).unlink(), allow_absent_python=True)
    assert stripped['problems'] == [] and stripped['absent_python'] == [py]
    assert problems(lambda d, r: (d / data).unlink(), allow_absent_python=True)['problems']
    assert identity.verify_snapshot(tmp_path / 'snap', {})['problems']


def write_proof(path, **values):
    path.write_text(yaml.safe_dump(values))
    return path


def test_parking_prerequisite_requires_live_current_versioned_exact_stage(fake, tmp_path):
    root, prefix = fake
    current = identity.source_identity(root, 'parking')
    good = {'status': 'PASS', 'evidence_kind': 'live', 'stage': 'active_segment0',
            'source_identity': current, 'weight_mode': 'fixed', 'adaptive_shadow': True}
    assert require_prerequisite(root, 1, write_proof(tmp_path / 'p.yaml', **good))
    # Intended supersession: an active_full live PASS covers segment-limited stages.
    full = write_proof(tmp_path / 'full.yaml', **dict(good, stage='active_full'))
    assert require_prerequisite(root, 1, full)
    assert require_prerequisite(root, 3, full, full_mission=True)
    rejected = [
        dict(good, stage='shadow'),                                  # wrong stage
        dict(good, status='FAILED'),
        dict(good, evidence_kind='historical_replay'),               # replay never promotes
        {k: v for k, v in good.items() if k != 'evidence_kind'},     # legacy proof
        dict(good, source_identity=current.split(':')[-1]),          # legacy bare digest
        dict(good, source_identity=identity.source_identity(root, 'full')),  # wrong scope
        dict(good, weight_mode='adaptive', adaptive_shadow=False),  # adaptive admission
        {k: v for k, v in good.items() if k != 'weight_mode'},      # unmeasured mode
        dict(good, adaptive_shadow='True'),                          # non-boolean shadow
        dict(good, adaptive_shadow=None),
    ]
    for number, proof in enumerate(rejected):
        with pytest.raises(RuntimeError, match='predecessor'):
            require_prerequisite(root, 1, write_proof(tmp_path / f'r{number}.yaml', **proof))
    with pytest.raises(RuntimeError, match='active_full'):
        require_prerequisite(root, 3, write_proof(tmp_path / 'seg.yaml', **good),
                             full_mission=True)
    with pytest.raises(RuntimeError):
        require_prerequisite(root, 1, tmp_path / 'absent.yaml')
    proof = write_proof(tmp_path / 'keep.yaml', **good)
    (root / PKG / 'nmpc_active_node.py').write_text('# road-only change\n')
    assert require_prerequisite(root, 1, proof)                       # parking scope unaffected
    (prefix / SHARE / 'accel_map.csv').write_text('changed\n')        # modified installed dep
    with pytest.raises(RuntimeError, match='predecessor'):
        require_prerequisite(root, 1, proof)
    (prefix / SHARE / 'accel_map.csv').unlink()
    with pytest.raises(RuntimeError, match='Missing source identity input'):
        require_prerequisite(root, 1, proof)


def test_road_predecessor_requires_live_road_scope_and_calibration(fake, tmp_path):
    from run_nmpc_active import road_predecessor

    root, _ = fake
    road = identity.source_identity(root, 'road')
    stage = tmp_path / 'results/nmpc_active/E'
    good = {'status': 'PASS', 'evidence_kind': 'live', 'stage': 'E', 'source_identity': road,
            'actuator_config_sha256': 'cal'}
    rejected = [dict(good, status='FAILED'), dict(good, stage='D'),
                dict(good, evidence_kind='historical_replay'),
                {k: v for k, v in good.items() if k != 'evidence_kind'},
                dict(good, source_identity=identity.source_identity(root, 'full')),
                dict(good, source_identity=road.split(':')[-1]),
                dict(good, actuator_config_sha256='other')]
    for number, proof in enumerate(rejected):
        (stage / f'0{number}').mkdir(parents=True)
        write_proof(stage / f'0{number}/validation.yaml', **proof)
    (stage / '00_bad').mkdir()
    (stage / '00_bad/validation.yaml').write_text(': [unclosed')
    assert road_predecessor(tmp_path, 'E', 'cal', road) is None
    (stage / '1_good').mkdir()
    write_proof(stage / '1_good/validation.yaml', **good)
    assert road_predecessor(tmp_path, 'E', 'cal', road) == stage / '1_good/validation.yaml'
    (root / PKG / 'nmpc_road_gate.py').write_text('# gate change\n')
    assert road_predecessor(tmp_path, 'E', 'cal', identity.source_identity(root, 'road')) is None


def test_runtime_snapshot_and_calibration_use_scoped_identity_module():
    source = (ROOT / 'scripts/nmpc_parking_runtime.py').read_text()
    assert '/home/' not in source and 'interface_share()' in source
    assert "write_snapshot(root, 'parking'" in source
    receipt = identity.source_manifest(ROOT, 'parking')
    assert json.loads(json.dumps(receipt)) == receipt
    assert all(len(v) == 64 and int(v, 16) >= 0 for v in receipt.values())
    accel = (identity.interface_share() / 'accel_map.csv').read_bytes()
    label = 'ament/autoware_carla_interface/' + SHARE + 'accel_map.csv'
    assert hashlib.sha256(accel).hexdigest() == receipt[label]


def test_missing_planner_library_fails_closed(fake):
    root, _ = fake
    (root / OVERLAY / PLANNER[1][len('planner_overlay/'):]).unlink()
    assert identity.source_identity(root, 'parking')
    for scope in ('road', 'full'):
        with pytest.raises(RuntimeError, match='planner_overlay'):
            identity.source_identity(root, scope)


def run_active(monkeypatch, argv, proof):
    """Run run_nmpc_active.main() only up to its pre-CARLA admission checks."""
    import run_context_adaptive_nmpc
    import run_nmpc_active

    calls = []

    def shadow(results, full_identity):
        calls.append((results, full_identity))
        if proof is None:
            raise RuntimeError('Current-source adaptive shadow Full Mission PASS is required')
        return proof

    monkeypatch.setattr(run_context_adaptive_nmpc, 'require_shadow_proof', shadow)
    monkeypatch.setattr(run_nmpc_active, 'road_predecessor', lambda *a: None)
    monkeypatch.setattr(sys, 'argv', ['run_nmpc_active.py', *argv])
    with pytest.raises(SystemExit) as stopped:
        run_nmpc_active.main()
    return stopped.value.code, calls


@pytest.mark.parametrize('stage', ['C', 'D', 'E', 'FULL'])
def test_direct_adaptive_drive_requires_current_full_shadow_proof(
        monkeypatch, tmp_path, capsys, stage):
    monkeypatch.setenv('NMPC_CONTEXT_RESULTS', str(tmp_path))
    code, calls = run_active(monkeypatch, ['--stage', stage, '--weight-mode', 'adaptive'], None)
    assert code == 2 and 'adaptive shadow' in capsys.readouterr().err
    assert calls == [(tmp_path, identity.source_identity(ROOT, 'full'))]
    code, calls = run_active(monkeypatch, ['--stage', stage, '--weight-mode', 'adaptive'],
                             tmp_path / 'shadow/summary.yaml')
    assert code == 2 and len(calls) == 1      # admitted; then the road predecessor gate


@pytest.mark.parametrize('argv', [
    ['--stage', 'FULL'], ['--stage', 'FULL', '--adaptive-shadow'], ['--stage', 'E'],
    ['--stage', 'B', '--weight-mode', 'adaptive'],
])
def test_fixed_and_fixed_shadow_runs_do_not_require_shadow_proof(monkeypatch, capsys, argv):
    code, calls = run_active(monkeypatch, argv, None)
    assert code == 2 and calls == []
    assert 'has no current-source live PASS evidence' in capsys.readouterr().err


def test_adaptive_stages_record_full_scope_and_fixed_stages_road():
    from run_nmpc_active import evidence_scope

    for stage in 'ABCDE':
        assert evidence_scope(stage, 'fixed') == 'road'
    assert evidence_scope('FULL', 'fixed') == evidence_scope('FULL', 'adaptive') == 'full'
    for stage in 'CDE':
        assert evidence_scope(stage, 'adaptive') == 'full'
    assert evidence_scope('A', 'adaptive') == evidence_scope('B', 'adaptive') == 'road'
