#!/usr/bin/env python3
"""Replay protected parking inputs through the adaptive policy and same solver."""

import argparse
import csv
from dataclasses import asdict
from functools import partial
import json
from pathlib import Path
import sys
from types import SimpleNamespace

import yaml

ROOT = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(ROOT / 'ros2_ws/src/project_support'), str(ROOT / 'scripts')]
from project_support.hybrid_astar_parking import HybridAStar, Vehicle  # noqa: E402,I100
from project_support.nmpc.config import load_config  # noqa: E402,I100
from project_support.nmpc.context_runtime import ContextRuntime  # noqa: E402,I100
from project_support.nmpc.evidence import new_directory, statistics  # noqa: E402,I100
from project_support.nmpc.parking_coordinates import model_horizon, model_state  # noqa: E402,I100
from project_support.nmpc.reference import reference_horizon  # noqa: E402,I100
from project_support.nmpc.solver import KinematicNMPC  # noqa: E402,I100
from project_support.reference_trajectory import (  # noqa: E402,I100
    FinalGoal,
    ReferencePoint,
    ReferenceTrajectory,
)


def main():
    """Save fresh offline evidence; no live-control or geometry changes."""
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('parking', type=Path)
    args = parser.parse_args()
    out = new_directory(ROOT / 'results/context_adaptive_nmpc/offline')
    print(out, flush=True)
    data = json.loads((args.parking / 'reference.json').read_text())
    data['points'] = tuple(ReferencePoint(**p) for p in data['points'])
    data['final_goal'] = FinalGoal(**data['final_goal'])
    reference = ReferenceTrajectory(**data)
    vehicle = yaml.safe_load((args.parking / 'result.yaml').read_text())['vehicle']
    geometry = SimpleNamespace(vehicle=Vehicle(**vehicle))
    to_axle = partial(HybridAStar.axle, geometry)
    config, weights, _ = load_config(
        ROOT / 'configs/nmpc_shadow.yaml', ROOT / 'configs/carla.yaml'
    )
    solver = KinematicNMPC(config, weights)
    runtime = ContextRuntime(ROOT, out, solver, 'adaptive')
    rows = list(csv.DictReader((args.parking / 'parking_control.csv').open()))
    times, failures, false_beta, max_beta, entries = [], [], 0, 0.0, []
    previous_beta = 0.0
    try:
        for row in rows:
            state = [float(row[k]) for k in ('x', 'y', 'yaw', 'v')]
            previous = [float(row[k]) for k in ('previous_a', 'previous_delta')]
            sid, stamp = int(row['segment_id']), float(row['sim_time'])
            hit = reference.project(*state[:2], frame_id='map', segment_id=sid)
            horizon = reference_horizon(reference, hit, config)
            model = model_horizon(horizon, to_axle)
            model_x = model_state(state, to_axle)
            policy = runtime.prepare(
                reference, hit, horizon, stamp, model_horizon=model, to_axle=to_axle
            )
            result = solver.solve(model_x, model, previous, timestamp=stamp, **policy)
            try:
                runtime.record(state, model_x, model, previous, result, stamp, row['phase'])
            except ValueError as error:
                failures.append(str(error))
            times.append(result.solve_time_ms)
            beta = runtime.diagnostic['beta']
            eligible = (
                reference.final_goal_valid
                and reference.segments[sid][-1].is_final_goal
                and reference.goal_in_horizon(hit, config.dt, config.N + 1)
            )
            false_beta += int(beta > 0 and not eligible)
            max_beta = max(max_beta, beta)
            if beta > 0 and previous_beta == 0:
                entries.append(
                    {
                        'sim_time': stamp,
                        'remaining': reference.remaining_to_goal(hit),
                        'beta': beta,
                        'goal_node': runtime.diagnostic['goal_node'],
                    }
                )
            previous_beta = beta
    finally:
        runtime.close()
    checks = {
        'all_solves_successful': not failures,
        'false_beta_zero': false_beta == 0,
        'beta_activated': max_beta > 0.99,
        'p95_under_50': statistics(times)['p95'] < 50,
        'overrun_zero': max(times) < 100,
    }
    summary = {
        'status': 'PASS' if all(checks.values()) else 'FAILED',
        'checks': checks,
        'baseline_input': str(args.parking),
        'solver_count': len(times),
        'failures': failures,
        'solver_ms': statistics(times),
        'beta_first_entries': entries,
        'beta_maximum': max_beta,
        'config': asdict(config),
        'live_validation': False,
    }
    (out / 'summary.yaml').write_text(yaml.safe_dump(summary, sort_keys=False))
    print(yaml.safe_dump(summary, sort_keys=False))
    return 0 if summary['status'] == 'PASS' else 2


if __name__ == '__main__':
    raise SystemExit(main())
