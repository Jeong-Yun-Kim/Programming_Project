#!/usr/bin/env python3
"""Evidence-gated context validation using the existing parking and Main runners."""

import argparse
from datetime import datetime, timezone
import hashlib
import json
import os
from pathlib import Path
import signal
import subprocess
import sys
import time

import yaml

ROOT = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(ROOT / 'scripts'), str(ROOT / 'ros2_ws/src/project_support')]
from nmpc_parking_validation import source_identity, STAGES  # noqa: E402,I100

OBSERVER = ROOT / 'scripts/observe_nmpc_handoff.py'


def shadow_evidence_hashes(folder):
    """Bind a live shadow approval to the immutable evidence published in that run."""
    hashes = {}
    for name in ('request.json', 'full_directory.txt', 'handoff_events.jsonl',
                 'ownership_observer.jsonl', 'strict_audit/acceptance.yaml',
                 'context.csv', 'solver.csv'):
        path = folder / name
        if not path.is_file() or not path.stat().st_size:
            raise ValueError(f'Missing shadow evidence: {name}')
        digest = hashlib.sha256()
        with path.open('rb') as stream:
            for chunk in iter(lambda: stream.read(1024 * 1024), b''):
                digest.update(chunk)
        hashes[name] = digest.hexdigest()
    return hashes


def live_proof(path, identity, stage):
    """Only a live terminal verdict for this stage and its current inputs counts."""
    try:
        proof = yaml.safe_load(path.read_text())
    except (OSError, yaml.YAMLError):
        return False
    return (isinstance(proof, dict) and proof.get('status') == 'PASS'
            and proof.get('stage') == stage and proof.get('evidence_kind') == 'live'
            and proof.get('source_identity') == identity
            and (path.name != 'validation.yaml' or stage not in STAGES or
                 (proof.get('weight_mode') == 'fixed' and
                  isinstance(proof.get('adaptive_shadow'), bool)))
            and (path.name != 'summary.yaml' or
                 (proof.get('adaptive_shadow') is True and proof.get('weight_mode') == 'fixed')))


def latest_proof(stage):
    """Reuse only successful evidence produced by the current source."""
    identity = source_identity(ROOT, 'parking')
    for path in sorted(
        (ROOT / 'results/nmpc_parking' / stage).glob('*/validation.yaml'), reverse=True
    ):
        if live_proof(path, identity, stage):
            return path
    return None


def require_shadow_proof(context_results, identity):
    """Require a completed fixed-actual, adaptive-shadow run and its audit evidence."""
    required_checks = (
        'strict_full_acceptance', 'requested_controller', 'expected_cusp_observations',
        'beta_zero_at_observed_cusps', 'road_context_matches_solves',
        'parking_context_matches_solves',
    )
    for path in sorted((context_results / 'shadow').glob('*/summary.yaml'), reverse=True):
        if not live_proof(path, identity, 'shadow'):
            continue
        try:
            summary = yaml.safe_load(path.read_text())
            checks = summary['checks']
            acceptance = yaml.safe_load((path.parent / 'strict_audit/acceptance.yaml').read_text())
            if (isinstance(checks, dict) and set(required_checks) <= checks.keys()
                    and all(v is True for v in checks.values())
                    and isinstance(acceptance, dict) and acceptance.get('status') == 'PASS'
                    and acceptance.get('evidence_kind') == 'live'
                    and summary.get('evidence_sha256') == shadow_evidence_hashes(path.parent)):
                return path
        except (OSError, KeyError, TypeError, ValueError, yaml.YAMLError):
            continue
    raise RuntimeError('Current-source adaptive shadow Full Mission PASS is required')


def prepare(folder):
    """Refresh the existing fixed parking admission stages without bypassing any guard."""
    prerequisite = None
    for stage in STAGES:
        accepted = latest_proof(stage)
        if accepted:
            prerequisite = accepted
            continue
        command = ['bash', 'scripts/run_nmpc_parking.sh', '--stage', stage]
        if prerequisite:
            command += ['--prerequisite', str(prerequisite)]
        environment = dict(os.environ, NMPC_WEIGHT_MODE='fixed', NMPC_ADAPTIVE_SHADOW='1')
        print('PREPARING', stage, flush=True)
        with (folder / (stage + '.log')).open('x') as stream:
            result = subprocess.run(
                command, cwd=ROOT, env=environment, stdout=stream, stderr=subprocess.STDOUT
            )
        prerequisite = latest_proof(stage)
        if result.returncode or prerequisite is None:
            raise RuntimeError('Current-source parking stage failed: ' + stage)
        print('PASS', stage, prerequisite, flush=True)
    return prerequisite


def full_mission(folder, mode, shadow, context_results):
    """Observe strict handoff while the established Main runner owns the lifecycle."""
    prerequisite = latest_proof('active_full')
    if not prerequisite:
        raise RuntimeError('Run prepare first: current-source parking admission is missing')
    identity = source_identity(ROOT, 'full')
    if mode == 'adaptive':
        require_shadow_proof(context_results, identity)
    environment = dict(
        os.environ,
        PARKING_CONTROLLER_MODE='nmpc_parking_active',
        PARKING_NMPC_PREREQUISITE=str(prerequisite),
        NMPC_CONTEXT_RESULTS=str(context_results),
    )
    command = ['bash', 'scripts/run_nmpc_active.sh', '--stage', 'FULL', '--weight-mode', mode]
    if shadow:
        command.append('--adaptive-shadow')
    with (folder / 'observer.log').open('x') as log:
        observer = subprocess.Popen(
            [sys.executable, str(OBSERVER), str(folder)],
            stdout=log,
            stderr=subprocess.STDOUT,
        )
        child = None
        observer_lost = False
        try:
            end = time.monotonic() + 10
            graph = folder / 'ownership_observer.jsonl'
            while not graph.is_file() or graph.stat().st_size == 0:
                if observer.poll() is not None or time.monotonic() > end:
                    raise RuntimeError('Passive handoff observer failed to start')
                time.sleep(0.1)
            with (folder / 'full.log').open('x') as stream:
                child = subprocess.Popen(
                    command, cwd=ROOT, env=environment, stdout=stream, stderr=subprocess.STDOUT
                )
                while child.poll() is None:
                    if observer.poll() is not None:
                        observer_lost = True
                        child.send_signal(signal.SIGINT)
                        break
                    time.sleep(.1)
                code = child.wait()
        finally:
            try:
                if child and child.poll() is None:
                    child.send_signal(signal.SIGINT)
                    child.wait(timeout=100)
            finally:
                try:
                    (folder / 'stop_observer').touch(exist_ok=False)
                    observer.wait(timeout=10)
                except subprocess.TimeoutExpired:
                    observer.terminate()
                    observer.wait(timeout=5)
                    raise RuntimeError('Passive handoff observer did not finish')
                finally:
                    if child is not None:
                        full = record_full_run(folder, child.returncode)
    if observer_lost or observer.returncode:
        raise RuntimeError(f'Passive handoff observer exited with {observer.returncode}')
    print('FULL', full, 'exit', code, flush=True)
    if code:
        raise RuntimeError('Main Full Mission failed; raw evidence preserved')
    if not live_proof(full / 'validation.yaml', identity, 'FULL'):
        raise RuntimeError('Missing current-source live FULL road approval')
    from analyze_context_adaptive_nmpc import analyze_context, read_report, write_yaml
    validation = read_report(full / 'validation.yaml')
    mission_name, = validation['main_directories']
    mission = Path(mission_name).resolve()
    if mission.parent != ROOT / 'results/main_full_mission':
        raise RuntimeError('Unexpected live Main mission directory')
    summary = analyze_context(folder, full, mission, folder, replay=False, identity=identity)
    if shadow:
        summary['evidence_sha256'] = shadow_evidence_hashes(folder)
    if source_identity(ROOT, 'full') != identity:
        raise RuntimeError('Source identity changed during the live mission')
    write_yaml(folder / 'summary.yaml', summary)
    if summary['status'] != 'PASS':
        raise RuntimeError('Context/strict acceptance failed')


def record_full_run(folder, code):
    """Preserve the child run ID even when the observer or parent fails."""
    lines = (folder / 'full.log').read_text().splitlines()
    locations = [line.removeprefix('ACTIVE EVIDENCE ').strip() for line in lines
                 if line.startswith('ACTIVE EVIDENCE ')]
    if code and not locations:
        reason = next((line for line in reversed(lines) if line.strip()), 'no child diagnostic')
        raise RuntimeError(f'FULL exited {code} before creating evidence: {reason}')
    if len(locations) != 1:
        raise RuntimeError('Child did not identify one FULL road evidence directory')
    full = Path(locations[0]).resolve()
    if full.parent != ROOT / 'results/nmpc_active/FULL':
        raise RuntimeError('Child reported an unexpected FULL evidence directory')
    with (folder / 'full_directory.txt').open('x') as stream:
        stream.write(str(full) + '\n')
    return full


def main():
    """Choose preparatory admission, fixed-actual shadow, or adaptive Full Mission."""
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('stage', choices=('prepare', 'shadow', 'mission'))
    parser.add_argument('--weight-mode', choices=('fixed', 'adaptive'), default='adaptive')
    parser.add_argument(
        '--context-results', type=Path, default=ROOT / 'results/context_adaptive_nmpc',
        help='Context run output root, also used to find live shadow approvals')
    args = parser.parse_args()
    kind = {'prepare': 'active', 'shadow': 'shadow', 'mission': 'full_mission'}[args.stage]
    folder = (
        args.context_results.resolve()
        / kind
        / datetime.now(timezone.utc).strftime('%Y%m%dT%H%M%S_%fZ')
    )
    folder.mkdir(parents=True, exist_ok=False)
    print('CONTEXT EVIDENCE', folder, flush=True)
    (folder / 'request.json').write_text(json.dumps(
        {'stage': args.stage, 'weight_mode': args.weight_mode}, indent=2))
    try:
        if args.stage == 'prepare':
            proof = prepare(folder)
            (folder / 'preparation.yaml').write_text(
                yaml.safe_dump(
                    {
                        'status': 'PASS',
                        'parking_prerequisite': str(proof),
                        'source_identity': source_identity(ROOT, 'parking'),
                    }
                )
            )
        else:
            full_mission(
                folder,
                'fixed' if args.stage == 'shadow' else args.weight_mode,
                args.stage == 'shadow',
                args.context_results.resolve(),
            )
    except Exception as error:
        (folder / 'failure.yaml').write_text(
            yaml.safe_dump(
                {'status': 'FAILED', 'evidence_kind': 'live', 'stage': args.stage,
                 'error': str(error)}
            )
        )
        print(type(error).__name__, str(error), flush=True)
        return 2
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
