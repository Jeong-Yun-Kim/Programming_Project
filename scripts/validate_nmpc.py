#!/usr/bin/env python3
"""Deterministic cold/warm solver benchmark, never contacts ROS or CARLA."""

import argparse
from dataclasses import asdict
from pathlib import Path
import sys

import numpy as np
import yaml

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / 'ros2_ws/src/project_support'))
from project_support.nmpc.config import load_config  # noqa: E402,I100
from project_support.nmpc.evidence import (  # noqa: E402,I100
    new_directory, source_hashes, statistics)
from project_support.nmpc.model import step  # noqa: E402,I100
from project_support.nmpc.reference import reference_horizon  # noqa: E402,I100
from project_support.nmpc.solver import KinematicNMPC  # noqa: E402,I100
from project_support.reference_trajectory import (  # noqa: E402,I100
    ReferencePoint, ReferenceTrajectory)


def case(name, config, *, lateral=0.0, heading=0.0):
    """Synthetic, physically consistent body poses, including negative speed."""
    speed = -0.7 if name == 'reverse' else (2.0 if name == 'stop' else 3.0)
    delta = (
        0.15
        if name in ('curve', 'positive_curve', 'yaw_wrap')
        else (-0.15 if name == 'negative_curve' else 0.0)
    )
    states = [np.array((0.0, 0.0, 3.12 if name == 'yaw_wrap' else 0.0, speed))]
    for k in range(config.N):
        a = -min(1.0, states[-1][3] / config.dt) if name == 'stop' else 0.0
        states.append(step(states[-1], (a, delta), config.dt, config.wheelbase))
    points = tuple(
        ReferencePoint(
            k * config.dt,
            float(x),
            float(y),
            float(np.arctan2(np.sin(psi), np.cos(psi))),
            float(v if abs(v) > 1e-10 else 0.0),
            np.tan(delta) / config.wheelbase,
            -1 if name == 'reverse' else 1,
            0,
            abs(v) <= 1e-10,
        )
        for k, (x, y, psi, v) in enumerate(states)
    )
    reference = ReferenceTrajectory(
        'synthetic:' + name, 'deterministic_fixture', 'map', points, speed_interpolation=False
    )
    hit = reference.project(0.0, 0.0, frame_id='map')
    horizon = reference_horizon(reference, hit, config)
    state = states[0].copy()
    if name == 'straight':
        state[3] = 1.0
    if name == 'reverse':
        state[3] = -0.3
    state[1] += lateral
    state[2] += heading
    return state, horizon


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--repeats', type=int, default=100)
    args = parser.parse_args()
    if args.repeats < 2:
        parser.error('At least two repetitions required')
    config, weights, _ = load_config(
        ROOT / 'configs/nmpc_shadow.yaml', ROOT / 'configs/carla.yaml'
    )
    directory = new_directory(ROOT / 'results/nmpc_shadow/offline')
    solver = KinematicNMPC(config, weights)
    report, timings, rows = {}, [], []
    for name in ('straight', 'curve', 'stop', 'reverse'):
        state, reference = case(name, config)
        for mode in ('cold', 'warm'):
            solver.reset('BENCHMARK_CASE')
            samples = []
            for i in range(args.repeats):
                if mode == 'cold':
                    solver.reset('COLD_BENCHMARK')
                result = solver.solve(state, reference, timestamp=i * config.dt)
                rows.append(
                    {
                        'case': name,
                        'mode': mode,
                        'repeat': i,
                        'success': result.success,
                        'status': result.status,
                        'solve_time_ms': result.solve_time_ms,
                        'iterations': result.iterations,
                        'warm_start_used': result.warm_start_used,
                        'constraint_violation': result.max_constraint_violation,
                    }
                )
                if not result.success:
                    (directory / 'failure.yaml').write_text(yaml.safe_dump(rows[-1]))
                    raise RuntimeError(str(rows[-1]))
                # Warm statistics exclude the explicit initial cold solve.
                if mode == 'cold' or i > 0:
                    samples.append(result.solve_time_ms)
            report[name + '_' + mode] = statistics(samples)
            timings.extend(samples)
    import casadi
    import csv

    with (directory / 'solver.csv').open('x', newline='') as stream:
        writer = csv.DictWriter(stream, fieldnames=list(rows[0]))
        writer.writeheader()
        writer.writerows(rows)
    sources = [Path(__file__), ROOT / 'configs/nmpc_shadow.yaml', ROOT / 'configs/carla.yaml']
    sources += list((ROOT / 'ros2_ws/src/project_support/project_support/nmpc').glob('*.py'))
    summary = {
        'kind': 'offline_synthetic_benchmark',
        'casadi': casadi.__version__,
        'backend': 'IPOPT',
        'config': asdict(config),
        'weights': asdict(weights),
        'cases': report,
        'aggregate_ms': statistics(timings),
        'solves': len(rows),
        'failures': 0,
        'source_sha256': source_hashes(sources),
        'limitation': ('Repeated identical synthetic inputs; '
                       'not live performance or controller comparison'),
    }
    with (directory / 'summary.yaml').open('x') as stream:
        yaml.safe_dump(summary, stream, sort_keys=False)
    print(directory)
    print(yaml.safe_dump(summary['aggregate_ms']))


if __name__ == '__main__':
    main()
