#!/usr/bin/env python3
"""Evidence-gated context validation using the existing parking and Main runners."""

import argparse
from datetime import datetime, timezone
import json
import os
from pathlib import Path
import shutil
import signal
import subprocess
import sys
import time

import yaml

ROOT = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(ROOT / 'scripts'), str(ROOT / 'ros2_ws/src/project_support')]
from nmpc_parking_validation import source_identity, STAGES  # noqa: E402,I100

OBSERVER = ROOT / 'results/nmpc_handoff/20261110T152058_721373Z/observe_handoff.py'


def latest_proof(stage):
    """Reuse only successful evidence produced by the current source."""
    for path in sorted(
        (ROOT / 'results/nmpc_parking' / stage).glob('*/validation.yaml'), reverse=True
    ):
        report = yaml.safe_load(path.read_text())
        if report.get('status') == 'PASS' and report.get('source_identity') == source_identity(
            ROOT
        ):
            return path
    return None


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


def full_mission(folder, mode, shadow):
    """Observe strict handoff while the established Main runner owns the lifecycle."""
    prerequisite = latest_proof('active_full')
    if not prerequisite:
        raise RuntimeError('Run prepare first: current-source parking admission is missing')
    if mode == 'adaptive':
        accepted = []
        for path in (ROOT / 'results/context_adaptive_nmpc/shadow').glob('*/summary.yaml'):
            proof = yaml.safe_load(path.read_text())
            if proof.get('status') == 'PASS' and proof.get('source_identity') == source_identity(
                ROOT
            ):
                accepted.append(path)
        if not accepted:
            raise RuntimeError('Current-source adaptive shadow Full Mission PASS is required')
    shutil.copyfile(OBSERVER, folder / 'observe_handoff.py')
    initial = set((ROOT / 'results/nmpc_active/FULL').glob('*/validation.yaml'))
    environment = dict(
        os.environ,
        PARKING_CONTROLLER_MODE='nmpc_parking_active',
        PARKING_NMPC_PREREQUISITE=str(prerequisite),
    )
    command = ['bash', 'scripts/run_nmpc_active.sh', '--stage', 'FULL', '--weight-mode', mode]
    if shadow:
        command.append('--adaptive-shadow')
    with (folder / 'observer.log').open('x') as log:
        observer = subprocess.Popen(
            [sys.executable, str(folder / 'observe_handoff.py')],
            stdout=log,
            stderr=subprocess.STDOUT,
        )
        child = None
        try:
            end = time.monotonic() + 10
            while not (folder / 'ownership_observer.jsonl').exists():
                if observer.poll() is not None or time.monotonic() > end:
                    raise RuntimeError('Passive handoff observer failed to start')
                time.sleep(0.1)
            with (folder / 'full.log').open('x') as stream:
                child = subprocess.Popen(
                    command, cwd=ROOT, env=environment, stdout=stream, stderr=subprocess.STDOUT
                )
                code = child.wait()
        finally:
            if child and child.poll() is None:
                child.send_signal(signal.SIGINT)
                child.wait(timeout=100)
            (folder / 'stop_observer').touch(exist_ok=False)
            observer.wait(timeout=10)
    reports = set((ROOT / 'results/nmpc_active/FULL').glob('*/validation.yaml')) - initial
    if len(reports) != 1:
        raise RuntimeError('Expected exactly one new full-mission report')
    full = reports.pop().parent
    (folder / 'full_directory.txt').write_text(str(full) + '\n')
    print('FULL', full, 'exit', code, flush=True)
    if code:
        raise RuntimeError('Main Full Mission failed; raw evidence preserved')
    analyzed = subprocess.run(
        [
            sys.executable,
            str(ROOT / 'scripts/analyze_context_adaptive_nmpc.py'),
            str(folder),
            str(full),
        ],
        cwd=ROOT,
    )
    if analyzed.returncode:
        raise RuntimeError('Context/strict acceptance failed')


def main():
    """Choose preparatory admission, fixed-actual shadow, or adaptive Full Mission."""
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('stage', choices=('prepare', 'shadow', 'mission'))
    parser.add_argument('--weight-mode', choices=('fixed', 'adaptive'), default='adaptive')
    args = parser.parse_args()
    kind = {'prepare': 'active', 'shadow': 'shadow', 'mission': 'full_mission'}[args.stage]
    folder = (
        ROOT
        / 'results/context_adaptive_nmpc'
        / kind
        / datetime.now(timezone.utc).strftime('%Y%m%dT%H%M%S_%fZ')
    )
    folder.mkdir(parents=True, exist_ok=False)
    print('CONTEXT EVIDENCE', folder, flush=True)
    (folder / 'request.json').write_text(json.dumps(vars(args), indent=2))
    try:
        if args.stage == 'prepare':
            proof = prepare(folder)
            (folder / 'preparation.yaml').write_text(
                yaml.safe_dump(
                    {
                        'status': 'PASS',
                        'parking_prerequisite': str(proof),
                        'source_identity': source_identity(ROOT),
                    }
                )
            )
        else:
            full_mission(
                folder,
                'fixed' if args.stage == 'shadow' else args.weight_mode,
                args.stage == 'shadow',
            )
    except Exception as error:
        (folder / 'failure.yaml').write_text(
            yaml.safe_dump(
                {'status': 'FAILED', 'error': str(error), 'source_identity': source_identity(ROOT)}
            )
        )
        print(type(error).__name__, str(error), flush=True)
        return 2
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
