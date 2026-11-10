#!/usr/bin/env python3
"""Correlate immutable shadow cycles with a completed, independent Main mission."""

import argparse
from bisect import bisect_left
import csv
from pathlib import Path
import sys

import yaml

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / 'ros2_ws/src/project_support'))
from project_support.nmpc.evidence import new_directory, statistics  # noqa: E402,I100


def read_rows(path):
    with Path(path).open() as stream:
        return list(csv.DictReader(stream))


def analyze(shadow, mission):
    report = yaml.safe_load((mission / 'result.yaml').read_text())
    rows = read_rows(shadow / 'solver.csv')
    telemetry = [r for r in read_rows(mission / 'road_telemetry.csv') if r['engaged'] == 'True']
    if not telemetry:
        raise ValueError('No engaged Main telemetry')
    start, end = float(telemetry[0]['simulation_time']), float(telemetry[-1]['simulation_time'])
    road = [r for r in rows if start <= float(r['sim_time']) <= end]
    solved = [r for r in road if r['solve_attempted'] == 'True']
    successes = [r for r in solved if r['success'] == 'True']
    signal, parking = report.get('signal', {}), report.get('parking', {})
    times = [float(r['simulation_time']) for r in telemetry]
    coverage = {
        key: []
        for key in (
            'START acceleration',
            'straight',
            'first curve',
            '2413 RED approach',
            '2413 stop',
            'GREEN restart',
            '2395 pass',
            'Parking Approach',
        )
    }
    for r in successes:
        t = float(r['sim_time'])
        i = min(len(times) - 1, bisect_left(times, t))
        if i and abs(times[i - 1] - t) < abs(times[i] - t):
            i -= 1
        if abs(times[i] - t) > 0.25:
            continue
        m = telemetry[i]
        v = float(m['ego_speed_mps'])
        d2413 = float(m['distance_to_2413_stop_line_m'])
        curvature = abs(float(r['reference_curvature']))
        conditions = {
            'START acceleration': t < start + 8 and v > 0.1 and float(r['nmpc_a']) > 0,
            'straight': v > 2 and curvature < 0.005,
            'first curve': v > 1 and curvature > 0.02 and d2413 > 0,
            '2413 RED approach': m['signal_2413'] == 'Red' and 0 < d2413 < 30 and v > 0.3,
            '2413 stop': m['signal_2413'] == 'Red' and 0 < d2413 < 5 and v < 0.1,
            'GREEN restart': signal['green_transition_time'] <= t <= signal['restart_time'] + 2
            and v > 0.3,
            '2395 pass': m['signal_2395'] == 'Green'
            and abs(float(m['distance_to_2395_stop_line_m'])) < 3
            and v > 0.3,
            'Parking Approach': float(m['parking_approach_distance_m']) < 5,
        }
        for key, condition in conditions.items():
            if condition:
                coverage[key].append(t)
    coverage = {
        key: {
            'successful_cycles': len(ts),
            'first_sim_time': min(ts) if ts else None,
            'last_sim_time': max(ts) if ts else None,
        }
        for key, ts in coverage.items()
    }
    nonroad = [
        r for r in rows if r['phase'] in ('WAIT_STOP', 'PARKING', 'PARKED', 'PARKING_FAILED')
    ]
    gear = parking.get('actual_gear_transitions', [])
    gear_safe = (
        len(gear) == 3
        and len(parking.get('GEAR_CHANGES', [])) == 3
        and all(
            g['speed_mps'] < 0.05
            and g['previous_speed_mps'] < 0.05
            and g['previous_brake'] >= 0.99
            for g in gear
        )
        and all(g['confirmed_hold_s'] >= 0.19 for g in parking['GEAR_CHANGES'])
    )
    ages = {
        key: statistics([float(r[key]) for r in road if r[key]])
        for key in ('reference_header_age_s', 'reference_receipt_age_s')
    }
    checks = {
        'main_success': report['status'] == 'SUCCESS',
        'stock_controller': '/stock/' in parking.get('handoff', {}).get('road_csv', ''),
        'parked': parking.get('state') == 'PARKED',
        'collision_zero': report.get('collisions') == [] and parking.get('collision_count') == 0,
        'red_zero': signal.get('red_overshoot') is False,
        'signals_verified': signal.get('status') == 'TRAFFIC_SIGNAL_VERIFIED',
        '2395_green_pass': signal.get('signal_2395_green_pass') is True,
        'directions_F_R_F_R': parking.get('directions') == [1, -1, 1, -1],
        'gear_safety': gear_safe,
        'clearance_preserved': parking.get('minimum_clearance_m', 0) >= 0.50,
        'all_live_phases_observed': all(v['successful_cycles'] > 0 for v in coverage.values()),
        'all_engaged_solves_succeeded': bool(solved) and len(solved) == len(successes),
        'no_engaged_input_gaps': all(r['status'] in ('SUCCESS', 'CLOCK_PAUSED') for r in road),
        'inactive_after_handoff': bool(nonroad)
        and all(
            r['status'] == 'NMPC_SHADOW_ROAD_INACTIVE' and r['solve_attempted'] != 'True'
            for r in nonroad
        ),
        'no_planning_stale': not (mission / 'trajectory_stale_diagnostics.json').exists()
        and all(ages[k]['max'] is not None and ages[k]['max'] <= 2 for k in ages),
    }
    solve_rate = (
        (len(solved) - 1) / (float(solved[-1]['wall_time']) - float(solved[0]['wall_time']))
        if len(solved) > 1
        else 0.0
    )
    checks['ten_hz'] = 9.5 <= solve_rate <= 10.5
    timing = statistics([float(r['solve_time_ms']) for r in solved])
    checks['p95_below_50_ms'] = timing['p95'] is not None and timing['p95'] < 50
    alarms = {}
    import json
    from collections import Counter

    alarms = dict(Counter(a for r in road for a in json.loads(r['alarms'])))
    result = {
        'acceptance_pass': all(checks.values()),
        'checks': checks,
        'shadow_evidence': str(shadow),
        'main_evidence': str(mission),
        'engaged_interval_sim_s': [start, end],
        'engaged_solves': len(solved),
        'engaged_successes': len(successes),
        'engaged_failures': len(solved) - len(successes),
        'solve_rate_wall_hz': solve_rate,
        'timing_ms': timing,
        'cycle_process_cpu_ms': statistics([float(r['process_cpu_ms']) for r in road]),
        'period_overruns': sum(r['period_overrun'] == 'True' for r in road),
        'missed_cycles': sum(int(r['missed_cycles']) for r in road),
        'max_abs_tracking': {
            key: max((abs(float(r[key])) for r in solved if r[key]), default=None)
            for key in ('e_y', 'e_psi', 'e_v')
        },
        'reference_ages': ages,
        'coverage': coverage,
        'alarms': alarms,
        'warm_solves': sum(r['warm_start_used'] == 'True' for r in solved),
        'stock_command_observations': sum(bool(r['a_stock'] and r['delta_stock']) for r in solved),
        'parking': {
            key: parking.get(key)
            for key in (
                'state',
                'directions',
                'collision_count',
                'minimum_clearance_m',
                'PARKING_FINAL_POSITION_ERROR',
                'PARKING_FINAL_YAW_ERROR',
                'final_speed_mps',
                'speed_metrics',
            )
        },
        'signals': {
            key: signal.get(key)
            for key in (
                'status',
                'red_overshoot',
                'stop_line_remaining_m',
                'restart_latency_s',
                'signal_2395_green_pass',
            )
        },
        'limitation': ('Observed Stock tracking and shadow proposals; '
                       'no controller performance comparison'),
    }
    return result


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('shadow', type=Path)
    parser.add_argument('mission', type=Path)
    args = parser.parse_args()
    result = analyze(args.shadow.resolve(), args.mission.resolve())
    folder = new_directory(args.shadow / 'analysis')
    with (folder / 'validation.yaml').open('x') as stream:
        yaml.safe_dump(result, stream, sort_keys=False)
    print(folder)
    print(yaml.safe_dump(result, sort_keys=False))
    if not result['acceptance_pass']:
        raise SystemExit(1)


if __name__ == '__main__':
    main()
