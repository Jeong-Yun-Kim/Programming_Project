#!/usr/bin/env python3
"""Audit context on one real mission; reuse the protected strict safety acceptance."""

import argparse
import csv
import json
import math
from pathlib import Path
import runpy
import sys

import matplotlib

matplotlib.use('Agg')
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402
import yaml  # noqa: E402

ROOT = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(ROOT / 'scripts'), str(ROOT / 'ros2_ws/src/project_support')]
from nmpc_parking_validation import source_identity  # noqa: E402,I100
from project_support.nmpc.context import load_context_config, smoothstep  # noqa: E402,I100
from project_support.nmpc.evidence import statistics  # noqa: E402,I100


def read_csv(path):
    with path.open() as stream:
        return list(csv.DictReader(stream))


def truth(value):
    return str(value).lower() == 'true'


def numbers(rows, key):
    return [float(row[key]) for row in rows if row.get(key) not in (None, '', 'unavailable')]


def alpha_group(rows):
    values = numbers(rows, 'alpha')
    return (
        {
            'samples': len(values),
            'mean': float(np.mean(values)),
            'min': min(values),
            'max': max(values),
        }
        if values
        else {'samples': 0}
    )


def command_comfort(streams):
    """Use the same signed NMPC-command definition across Road and Parking."""
    acceleration, steering, jerk, moving_jerk, rate = [], [], [], [], []
    for stream in streams:
        # Wall refresh can solve twice at one simulation stamp; retain the last output.
        rows = list({float(r['sim_time']): r for r in stream}.values())
        acceleration.extend(numbers(rows, 'nmpc_a'))
        steering.extend(numbers(rows, 'nmpc_delta'))
        for a, b in zip(rows, rows[1:]):
            dt = float(b['sim_time']) - float(a['sim_time'])
            if not 1e-6 < dt <= 0.5:
                continue
            j = (float(b['nmpc_a']) - float(a['nmpc_a'])) / dt
            jerk.append(j)
            rate.append((float(b['nmpc_delta']) - float(a['nmpc_delta'])) / dt)
            if abs(float(a['v'])) > 0.1 and abs(float(b['v'])) > 0.1:
                moving_jerk.append(j)

    def rms(values):
        return float(np.sqrt(np.mean(np.square(values)))) if values else None

    return {
        'basis': 'Signed actual NMPC output; one last sample per simulation stamp; '
        'finite differences only for 0 < dt <= .5 s within each controller stream. '
        'Moving means both adjacent absolute vehicle speeds > .1 m/s. '
        'These are command metrics, not measured body comfort.',
        'acceleration_rms_mps2': rms(acceleration),
        'jerk_rms_mps3': rms(jerk),
        'moving_max_jerk_mps3': max(map(abs, moving_jerk), default=None),
        'steering_rms_rad': rms(steering),
        'steering_rate_rms_radps': rms(rate),
        'command_samples': len(acceleration),
        'derivative_samples': len(jerk),
    }


def context_checks(streams, policy, provider):
    counts = {
        'nonfinite': 0,
        'weight_bound_violation': 0,
        'false_beta': 0,
        'alpha_slew_violation': 0,
        'beta_ramp_violation': 0,
        'active_injection_mismatch': 0,
        'filter_epoch_resets': 0,
    }
    beta_steps = []
    for rows in streams:
        for row in rows:
            for value in row.values():
                try:
                    number = float(value)
                except (ValueError, TypeError):
                    continue
                counts['nonfinite'] += int(not math.isfinite(number))
            alpha, beta = float(row['alpha']), float(row['beta'])
            active = row['weight_mode'] == 'adaptive'
            expected_weights = provider.weights(alpha) if active else provider.fixed
            for key in (*provider.names, 'terminal_y', 'terminal_psi', 'terminal_v'):
                counts['active_injection_mismatch'] += int(
                    abs(float(row['actual_' + key]) - getattr(expected_weights, key)) > 1e-12
                )
            counts['active_injection_mismatch'] += int(
                abs(float(row['actual_beta']) - (beta if active else 0.0)) > 1e-12
            )
            counts['weight_bound_violation'] += int(not 0 <= alpha <= 1 or not 0 <= beta <= 1)
            for key in provider.names:
                value = float(row[key])
                counts['weight_bound_violation'] += int(
                    not min(provider.low[key], provider.high[key]) - 1e-12
                    <= value
                    <= max(provider.low[key], provider.high[key]) + 1e-12
                )
            for key in ('terminal_y', 'terminal_psi', 'terminal_v', 'q_lateral_accel'):
                counts['weight_bound_violation'] += int(
                    abs(float(row[key]) - getattr(provider.fixed, key)) > 1e-12
                )
            for key, limit in provider.goal_weights.items():
                counts['weight_bound_violation'] += int(
                    abs(float(row['goal_' + key + '_weight']) - limit) > 1e-12
                    or abs(float(row['effective_goal_' + key + '_weight']) - beta * limit)
                    > 1e-12
                )
            gate = all(
                truth(row[k])
                for k in (
                    'final_goal_valid',
                    'final_segment',
                    'goal_in_horizon',
                    'trajectory_match',
                )
            )
            counts['false_beta'] += int(beta > 0 and not gate)
            expected = 0.0
            if gate:
                expected = smoothstep(
                    (policy.beta_start_distance - float(row['distance_to_final_goal']))
                    / (policy.beta_start_distance - policy.beta_full_distance)
                )
                expected *= smoothstep(
                    float(row['goal_horizon_margin_s']) / policy.beta_horizon_ramp_s
                )
            counts['beta_ramp_violation'] += int(abs(beta - expected) > 1e-10)
        for a, b in zip(rows, rows[1:]):
            dt = float(b['sim_time']) - float(a['sim_time'])
            if not 0 <= dt <= 0.5:
                counts['filter_epoch_resets'] += 1
                continue
            change = float(b['alpha']) - float(a['alpha'])
            cap = (policy.slew_rise if change >= 0 else policy.slew_fall) * min(0.1, dt)
            counts['alpha_slew_violation'] += int(abs(change) > cap + 1e-7)
            beta_steps.append(abs(float(b['beta']) - float(a['beta'])))
    counts['maximum_beta_sample_step'] = max(beta_steps, default=0.0)
    return counts


def graphs(folder, road, parking, markers, title):
    """Generate exportable presentation graphics with correctly aligned clock domains."""
    plt.rcParams.update(
        {
            'font.family': 'DejaVu Sans',
            'font.size': 11,
            'axes.spines.top': False,
            'axes.spines.right': False,
            'figure.facecolor': 'white',
            'axes.grid': True,
            'grid.alpha': 0.18,
        }
    )
    fig, axes = plt.subplots(3, 1, figsize=(13, 7.3), sharex=True, constrained_layout=True)
    for rows in (road, parking):
        t = numbers(rows, 'mission_time_s')
        axes[0].plot(t, numbers(rows, 'alpha'), color='#2767b2', linewidth=1.8)
        axes[1].plot(t, numbers(rows, 'beta'), color='#aa3788', linewidth=1.8)
        axes[2].plot(t, numbers(rows, 'v'), color='#233047', linewidth=1.5)
        axes[2].plot(
            t, numbers(rows, 'reference_v'), color='#d68a1a', linestyle='--', linewidth=1.3
        )
    axes[0].set(title=title, ylabel='Maneuver demand  α', ylim=(-0.04, 1.12))
    axes[1].set(ylabel='Final-goal precision  β', ylim=(-0.04, 1.12))
    axes[2].set(ylabel='Signed speed (m/s)', xlabel='Mission time (s)')
    axes[2].plot([], [], color='#233047', label='Vehicle')
    axes[2].plot([], [], color='#d68a1a', linestyle='--', label='Reference')
    axes[2].legend(loc='upper right', frameon=False, ncol=2)
    for i, (name, t) in enumerate(markers):
        for ax in axes:
            ax.axvline(t, color='#64748b', linewidth=0.8, alpha=0.5)
        axes[0].annotate(
            name,
            (t, 1.02),
            xytext=(2, 0 if i % 2 == 0 else -15),
            textcoords='offset points',
            fontsize=8,
            rotation=0,
        )
    fig.savefig(folder / 'alpha_beta_timeline.png', dpi=220)
    fig.savefig(folder / 'alpha_beta_timeline.svg')
    plt.close(fig)
    fig, axes = plt.subplots(3, 1, figsize=(13, 7.3), sharex=True, constrained_layout=True)
    for ax, keys in zip(
        axes,
        [
            ('q_y', 'q_psi', 'q_v'),
            ('q_jerk', 'q_steer_rate'),
            (
                'effective_goal_position_weight',
                'effective_goal_yaw_weight',
                'effective_goal_velocity_weight',
            ),
        ],
    ):
        for j, key in enumerate(keys):
            for i, rows in enumerate((road, parking)):
                ax.plot(
                    numbers(rows, 'mission_time_s'),
                    numbers(rows, key),
                    label=key.replace('effective_goal_', 'β × goal_') if i == 0 else None,
                    color=['#2767b2', '#aa3788', '#d68a1a'][j],
                    linewidth=1.6,
                )
        ax.legend(loc='upper left', frameon=False, ncol=3)
        ax.set_ylabel('Weight')
        for _, t in markers:
            ax.axvline(t, color='#64748b', linewidth=0.8, alpha=0.35)
    axes[0].set_title('Continuous weights · initial engineering configuration')
    axes[-1].set_xlabel('Mission time (s)')
    fig.savefig(folder / 'weights_timeline.png', dpi=220)
    fig.savefig(folder / 'weights_timeline.svg')
    plt.close(fig)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('folder', type=Path)
    parser.add_argument('full', type=Path)
    args = parser.parse_args()
    folder, full = args.folder.resolve(), args.full.resolve()
    audit = runpy.run_path(
        str(ROOT / 'results/nmpc_handoff/20261110T152058_721373Z/analyze_handoff.py')
    )['main']
    audit.__globals__['FOLDER'] = folder
    original_argv = sys.argv
    try:
        sys.argv = [str(audit.__code__.co_filename), str(full)]
        audit()
    finally:
        sys.argv = original_argv
    audit_folder = Path((folder / 'analysis_path.txt').read_text().strip())
    acceptance = yaml.safe_load((audit_folder / 'acceptance.yaml').read_text())
    mission = Path(acceptance['evidence']['main'])
    park_path = Path(acceptance['evidence']['parking'])
    park_report = yaml.safe_load((park_path / 'result.yaml').read_text())
    road, parking = read_csv(full / 'context.csv'), read_csv(park_path / 'context.csv')
    telemetry = read_csv(mission / 'road_telemetry.csv')
    offset = float(
        np.median(
            [float(r['carla_elapsed_seconds']) - float(r['simulation_time']) for r in telemetry]
        )
    )
    origin = float(road[0]['sim_time'])
    for rows, correction, domain in [
        (road, 0.0, 'ROS GameTime'),
        (parking, offset, 'CARLA elapsed'),
    ]:
        for row in rows:
            row['clock_domain'] = domain
            row['mission_time_s'] = float(row['sim_time']) - correction - origin
    combined = road + parking
    policy, provider = load_context_config(ROOT / 'configs/context_adaptive_nmpc.yaml')
    counts = context_checks([road, parking], policy, provider)
    times = numbers(combined, 'solver_time_ms')
    success = sum(r['solver_status'] == 'SUCCESS' for r in combined)
    activation = [r for r in combined if float(r['beta']) > 0]
    calm = [
        r
        for r in road
        if float(r['preview_curvature']) <= policy.curvature_low
        and float(r['preview_acceleration']) <= policy.acceleration_low
    ]
    curve = [r for r in road if float(r['preview_curvature']) >= 0.02]
    approach = [
        r
        for r in road
        if abs(float(r['reference_curvature'])) < policy.curvature_low
        and float(r['preview_curvature']) >= 0.02
    ]
    red = [r for r in road if r['signal_phase'] == 'Red']
    signal_approach = [
        r for r in red if float(r['preview_acceleration']) > policy.acceleration_low
    ]
    green = acceptance['signal']['green_transition_time']
    restart = [r for r in road if green <= float(r['sim_time']) <= green + 3]
    parking_approach = road[-20:]
    forward = [r for r in parking if r['phase'] == 'FOLLOW' and r['direction'] == '1']
    reverse = [r for r in parking if r['phase'] == 'FOLLOW' and r['direction'] == '-1']
    cusps = {
        sid: [
            r
            for r in parking
            if r['segment_id'] == str(sid)
            and r['distance_to_cusp']
            and float(r['distance_to_cusp']) < 0.3
        ]
        for sid in range(3)
    }
    context_summary = {
        name: alpha_group(rows)
        for name, rows in [
            ('calm_straight', calm),
            ('curve', curve),
            ('curve_approach', approach),
            ('signal_deceleration', signal_approach),
            ('RED_stop', [r for r in red if abs(float(r['v'])) < 0.05]),
            ('GREEN_restart', restart),
            ('Parking_Approach', parking_approach),
            ('parking_forward', forward),
            ('parking_reverse', reverse),
        ]
    }
    context_summary['cusp_peaks'] = {sid: alpha_group(rows) for sid, rows in cusps.items()}
    beta_summary = {
        name: max(numbers(rows, 'beta'), default=0.0)
        for name, rows in [
            ('road_maximum', road),
            ('signal_maximum', red),
            ('Parking_Approach_maximum', parking_approach),
            ('cusp_maximum', [r for rows in cusps.values() for r in rows]),
        ]
    }
    beta_summary.update(
        maximum=max(numbers(combined, 'beta')),
        first_activation={
            k: activation[0][k]
            for k in (
                'sim_time',
                'mission_time_s',
                'segment_id',
                'x',
                'y',
                'distance_to_final_goal',
                'goal_node',
                'beta',
            )
        }
        if activation
        else None,
        false_activation_count=counts['false_beta'],
    )
    checks = {
        'strict_full_acceptance': acceptance['status'] == 'PASS',
        'context_finite': counts['nonfinite'] == 0,
        'weights_bounded': counts['weight_bound_violation'] == 0,
        'beta_gate': counts['false_beta'] == 0,
        'alpha_slew': counts['alpha_slew_violation'] == 0,
        'beta_ramp': counts['beta_ramp_violation'] == 0,
        'beta_activated': bool(activation) and beta_summary['maximum'] > 0.99,
        'beta_during_follow': any(r['phase'] == 'FOLLOW' for r in activation),
        'active_weights_match_policy': counts['active_injection_mismatch'] == 0,
        'common_mode_road_and_parking': all(
            r['weight_mode'] == road[0]['weight_mode']
            and r['adaptive_shadow'] == road[0]['adaptive_shadow'] for r in combined
        ),
        'all_context_solves_successful': success == len(times),
        'context_p95_under_50': statistics(times)['p95'] < 50,
        'context_overruns_zero': max(times) < 100,
        'road_cte_guard': acceptance['road']['summary']['tracking']['e_y']['max_abs'] < 0.35,
        'no_clearance_fabrication': all(r['clearance_demand'] == 'unavailable' for r in combined),
    }
    markers = [('2413 RED', float(red[0]['mission_time_s']))] if red else []
    acquired_at = acceptance['strict_handoff']['parking_acquisition_epoch_s']
    observer_states = [
        json.loads(line)
        for line in (folder / 'handoff_events.jsonl').read_text().splitlines()
    ]
    acquisition_state = [
        e for e in observer_states if e['kind'] == 'odometry' and e['epoch'] <= acquired_at
    ][-1]
    markers += [
        ('GREEN', green - origin),
        ('2395', acceptance['signal_crossings']['2395']['sim_time'] - origin),
        ('Handoff', acquisition_state['state']['stamp'] - origin),
    ]
    markers += [
        ('Cusp ' + str(i + 1), g['time_s'] - offset - origin)
        for i, g in enumerate(park_report['GEAR_CHANGES'])
    ]
    if activation:
        markers.append(('Final β', float(activation[0]['mission_time_s'])))
    shadow = truth(road[0]['adaptive_shadow'])
    graphs(
        folder,
        road,
        parking,
        markers,
        'Adaptive shadow · fixed Common NMPC actual'
        if shadow
        else 'Context-Adaptive NMPC · Road + Parking Full Mission',
    )
    fields = list(dict.fromkeys(k for row in combined for k in row))
    with (folder / 'context.csv').open('x', newline='') as stream:
        writer = csv.DictWriter(stream, fields)
        writer.writeheader()
        writer.writerows(combined)
    solver_fields = [
        'mission_time_s',
        'sim_time',
        'clock_domain',
        'phase',
        'segment_id',
        'solver_status',
        'solver_time_ms',
        'actual_solver_status',
        'actual_solver_time_ms',
        'constraint_violation',
    ]
    with (folder / 'solver.csv').open('x', newline='') as stream:
        writer = csv.DictWriter(stream, solver_fields, extrasaction='ignore')
        writer.writeheader()
        writer.writerows(combined)
    summary = {
        'status': 'PASS' if all(checks.values()) else 'FAILED',
        'checks': checks,
        'weight_mode': road[0]['weight_mode'],
        'adaptive_shadow': shadow,
        'source_identity': source_identity(ROOT),
        'common_acceptance': str(audit_folder / 'acceptance.yaml'),
        'full': str(full),
        'main': str(mission),
        'parking': str(park_path),
        'clock_alignment': {'carla_minus_ros_s': offset, 'origin_ros_s': origin},
        'context_counts': counts,
        'alpha_observed': context_summary,
        'beta_observed': beta_summary,
        'evaluated_solver': {
            'total': len(times),
            'success': success,
            'failures': len(times) - success,
            'timing_ms': statistics(times),
            'overruns': sum(t > 100 for t in times),
        },
        'actual_solver': acceptance['solver_overall'],
        'road_tracking': acceptance['road']['summary']['tracking'],
        'parking_tracking': acceptance['parking_tracking'],
        'final_parking': acceptance['parking']['final'],
        'comfort': {
            'road': acceptance['road']['summary']['comfort'],
            'road_moving_max_jerk': acceptance['road']['moving_max_command_jerk'],
            'parking': acceptance['parking']['comfort'],
        },
        'command_comfort': command_comfort([road, parking]),
        'signals': acceptance['signal'],
        'strict_handoff': acceptance['strict_handoff'],
        'graphs': ['alpha_beta_timeline.png', 'weights_timeline.png'],
    }
    with (folder / 'summary.yaml').open('x') as stream:
        yaml.safe_dump(summary, stream, sort_keys=False)
    print('CONTEXT', summary['status'], checks, flush=True)
    return 0 if summary['status'] == 'PASS' else 2


if __name__ == '__main__':
    raise SystemExit(main())
