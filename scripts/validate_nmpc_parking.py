#!/usr/bin/env python3
"""Replay preserved parking telemetry through the unchanged common optimizer."""

import argparse
import csv
from datetime import datetime, timezone
import json
import math
from pathlib import Path
import sys
import time

import numpy as np
import yaml

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / 'ros2_ws/src/project_support'))
from project_support.nmpc.config import load_config  # noqa: E402,I100
from project_support.nmpc.parking import ParkingNMPC  # noqa: E402
from project_support.nmpc.solver import KinematicNMPC  # noqa: E402
from project_support.reference_trajectory import (  # noqa: E402
    FinalGoal,
    ReferencePoint,
    ReferenceTrajectory,
)


def load_reference(path):
    data = json.loads(Path(path).read_text())
    data['points'] = tuple(ReferencePoint(**p) for p in data['points'])
    data['final_goal'] = FinalGoal(**data['final_goal'])
    return ReferenceTrajectory(**data)


def replay(folder, output):
    config, weights, _ = load_config(
        ROOT / 'configs/nmpc_shadow.yaml', ROOT / 'configs/carla.yaml'
    )
    solver = KinematicNMPC(config, weights)
    consumer = ParkingNMPC(solver, load_reference(folder / 'reference.json'))
    source = yaml.safe_load((folder / 'result.yaml').read_text())
    rows = list(csv.DictReader((folder / 'telemetry.csv').open()))
    records, failures, previous, last_t = [], [], None, -math.inf
    for row in rows:
        t = float(row['time_s'])
        if row['phase'] != 'FOLLOW' or t - last_t < 0.099:
            continue
        state = [float(row[k]) for k in ('x', 'y', 'yaw', 'signed_speed_mps')]
        a = (state[3] - previous[1]) / (t - previous[0]) if previous else 0.0
        previous = (t, state[3])
        last_t = t
        # Historical CSV has commanded normalized steering, not measured tire
        # angle. This input source is explicitly labelled; live uses wheel data.
        delta = -float(row['steer']) * source['max_wheel_angle_rad']
        try:
            result, horizon, projection = consumer.solve(
                state,
                (a, delta),
                segment_id=int(row['segment']),
                actual_gear=int(row['actual_gear']),
                phase='FOLLOW',
                owned=True,
                sim_time=t,
                wall_time=time.monotonic(),
                state_age=0.0,
                reference_age=0.0,
            )
            records.append(
                {
                    'time': t,
                    'segment_id': int(row['segment']),
                    'direction': horizon.points[0].direction,
                    'solve_time_ms': result.solve_time_ms,
                    'status': result.status,
                    'a': result.first_acceleration,
                    'delta': result.first_steering,
                    'e_y': result.initial_errors.lateral,
                    'e_psi': result.initial_errors.yaw,
                    'e_v': result.initial_errors.velocity,
                    'remaining': projection.remaining_segment_distance,
                    'reference_v': [p.v_ref for p in horizon.points],
                    'predicted_v': result.predicted_states[:, 3].tolist(),
                    'violation': result.max_constraint_violation,
                    'warm': result.warm_start_used,
                    'reset': result.warm_start_reset_reason,
                }
            )
        except RuntimeError as error:
            failures.append({'time': t, 'segment_id': row['segment'], 'error': str(error)})
            # Replay must inspect every segment even after a failure. Actual
            # control latches failures and never uses this diagnostic reset.
            consumer = ParkingNMPC(solver, consumer.reference)
    times = [r['solve_time_ms'] for r in records]
    timing = dict(
        zip(
            ('mean', 'median', 'p95', 'max'),
            map(float, (np.mean(times), np.median(times), np.percentile(times, 95), max(times))),
        )
    )
    summary = {
        'kind': 'offline_historical_replay_not_live_shadow',
        'source': str(folder),
        'previous_delta_source': 'historical_command_not_measured_tire_angle',
        'solves': len(records) + len(failures),
        'success': len(records),
        'failures': failures,
        'segments': sorted({r['segment_id'] for r in records}),
        'timing_ms': timing,
    }
    output.mkdir(parents=True, exist_ok=False)
    (output / 'summary.yaml').write_text(yaml.safe_dump(summary, sort_keys=False))
    (output / 'solves.jsonl').write_text(
        ''.join(json.dumps(r, allow_nan=False) + '\n' for r in records)
    )
    print(yaml.safe_dump(summary, sort_keys=False))
    return 0 if not failures else 2


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('source', type=Path)
    parser.add_argument(
        '--output',
        type=Path,
        default=ROOT
        / 'results/nmpc_parking/replay'
        / datetime.now(timezone.utc).strftime('%Y%m%dT%H%M%S_%fZ'),
    )
    args = parser.parse_args()
    raise SystemExit(replay(args.source, args.output))
