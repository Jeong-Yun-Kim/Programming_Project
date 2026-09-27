#!/usr/bin/env python3
"""Run a batch in one CARLA/Autoware session, preserving every run result."""
import argparse
from datetime import datetime
import json
import math
import os
from pathlib import Path
import signal
import subprocess
import sys
import time

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / 'ros2_ws/src/project_support'))
from project_support.scenarios import load_scenario, safe_name


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--controller', default='stock', type=safe_name)
    parser.add_argument('--scenario', default='straight_30m', type=safe_name)
    parser.add_argument('--runs', type=int, default=1)
    parser.add_argument('--reuse-session', action='store_true', help='Attach to baseline launched with start_experiment:=false')
    parser.add_argument('--rviz', action='store_true', help='Display RViz when launching a new stack')
    parser.add_argument('--scenarios-file', type=Path, default=ROOT / 'configs/scenarios.yaml')
    parser.add_argument('--results-dir', type=Path, default=ROOT / 'results')
    parser.add_argument('--timeout', type=float, default=None, help='Per-run simulated driving seconds')
    parser.add_argument('--preparation-timeout', type=float, default=90.0)
    parser.add_argument('--settle', type=float, default=3.0)
    limits = dict(steering_reset_tolerance_rad=0.03, steering_reset_timeout_s=5.0,
                  goal_position_tolerance_m=None, goal_yaw_tolerance_deg=None,
                  goal_speed_tolerance_mps=None, goal_hold_s=1.0)
    for key, default in limits.items():
        parser.add_argument('--' + key.replace('_', '-'), type=float, default=default)
    args = parser.parse_args()
    if any(value is not None and (not math.isfinite(value) or value <= 0)
           for value in (getattr(args, key) for key in limits)):
        parser.error('steering reset and goal thresholds/timeouts must be finite and positive')
    if args.runs < 1 or args.settle < 0 or args.preparation_timeout <= 0 or (args.timeout is not None and args.timeout <= 0):
        parser.error('runs/timeouts must be positive; settle must be nonnegative')
    if args.controller != 'stock' and not args.reuse_session:
        parser.error('baseline.launch.py runs stock MPC/PID. For other controllers start their stack and use --reuse-session.')
    scenario = load_scenario(args.scenarios_file, args.scenario)
    timeout = args.timeout or scenario.get('timeout_s', 120.0)
    directory = args.results_dir.expanduser().resolve() / args.controller / args.scenario
    directory.mkdir(parents=True, exist_ok=True)
    before = set(directory.glob('run_*.json'))
    launch = 'experiment.launch.py' if args.reuse_session else 'baseline.launch.py'
    command = ['ros2', 'launch', 'project_support', launch,
               'goal_mode:=scenario', f'scenario:={args.scenario}', f'controller:={args.controller}',
               f'runs:={args.runs}', f'scenarios_file:={args.scenarios_file.resolve()}',
               f'results_dir:={args.results_dir.expanduser().resolve()}', f'run_timeout_s:={timeout}',
               f'preparation_timeout_s:={args.preparation_timeout}', f'settle_s:={args.settle}',
               'shutdown_on_complete:=true']
    command.extend(f'{key}:={getattr(args, key)}' for key in limits
                   if getattr(args, key) is not None)
    if not args.reuse_session:
        command.append(f'rviz:={str(args.rviz).lower()}')
    log_path = directory / f'session_{datetime.now():%Y%m%d_%H%M%S_%f}.log'
    print(' '.join(command), flush=True)
    print(f'Launch log: {log_path}', flush=True)
    env = dict(os.environ, ROS_LOG_DIR=str(ROOT / 'logs/ros'))
    with log_path.open('w') as log:
        try:
            process = subprocess.Popen(command, stdout=log, stderr=subprocess.STDOUT,
                                       env=env, start_new_session=True)
        except FileNotFoundError:
            parser.error('ros2 not found. source ros2_ws/install/setup.bash first.')
        deadline = time.monotonic() + 60 + args.runs * (args.preparation_timeout + timeout*4 + 100)
        seen = set()
        interrupted = False
        try:
            while process.poll() is None:
                for path in sorted(set(directory.glob('run_*.json')) - before - seen):
                    try:
                        metadata = json.loads(path.read_text())
                    except (OSError, ValueError):
                        continue
                    if metadata['status'] in ('success', 'failed'):
                        print(f'{path.stem}: {metadata["status"]} ({metadata.get("reason", "")})', flush=True)
                        seen.add(path)
                if time.monotonic() > deadline:
                    raise TimeoutError('Batch wall-clock watchdog expired')
                time.sleep(0.5)
        except (KeyboardInterrupt, TimeoutError) as exc:
            interrupted = True
            print(f'Stopping batch: {exc}', file=sys.stderr)
            os.killpg(process.pid, signal.SIGINT)
        finally:
            try:
                process.wait(timeout=20)
            except subprocess.TimeoutExpired:
                os.killpg(process.pid, signal.SIGTERM)
                try:
                    process.wait(timeout=10)
                except subprocess.TimeoutExpired:
                    os.killpg(process.pid, signal.SIGKILL)
                    process.wait()
    results = []
    for path in sorted(set(directory.glob('run_*.json')) - before):
        try:
            results.append(json.loads(path.read_text()))
        except (ValueError, OSError):
            results.append(dict(status='failed', reason='unreadable_metadata'))
    succeeded = sum(item.get('status') == 'success' for item in results)
    print(f'Finished: {succeeded}/{args.runs} successful. Results: {directory}', flush=True)
    log_text = log_path.read_text()
    batch_complete = f'Batch complete: runs={args.runs}, failures=0' in log_text
    if 'exit code -11' in log_text or 'exit code -9' in log_text:
        print(f'Autoware child process crash/forced termination recorded; inspect {log_path}. '
              'Run outcomes above describe driving and route cleanup.', file=sys.stderr)
    if interrupted or process.returncode or len(results) != args.runs or succeeded != args.runs or not batch_complete:
        print(f'Batch/launch did not finish successfully; inspect {log_path}. '
              'All generated run files are retained.', file=sys.stderr)
        return 1
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
