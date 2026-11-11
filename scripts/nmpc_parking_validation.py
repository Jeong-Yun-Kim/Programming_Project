"""Evidence-based stage admission and parking NMPC acceptance/metrics."""

import csv
import hashlib
import json
import math
from pathlib import Path

import numpy as np
import yaml


STAGES = ('shadow', 'active_segment0', 'active_segment01', 'active_segment012', 'active_full')


def source_files(root):
    return [
        *sorted((root / 'ros2_ws/src/project_support/project_support/nmpc').glob('*.py')),
        *[
            root / 'ros2_ws/src/project_support/project_support' / (n + '.py')
            for n in (
                'hybrid_astar_parking',
                'parking_control',
                'reference_trajectory',
                'reference_adapters',
                'parking_speed',
            )
        ],
        *[
            root / 'scripts' / n
            for n in (
                'run_parking.py',
                'nmpc_parking_runtime.py',
                'nmpc_parking_lease.py',
                'nmpc_parking_log.py',
                'nmpc_parking_validation.py',
                'run_nmpc_parking.py',
                'run_nmpc_parking.sh',
            )
        ],
        root / 'configs/nmpc_shadow.yaml',
        root / 'configs/context_adaptive_nmpc.yaml',
        root / 'configs/carla.yaml',
        root / 'configs/parking/reverse_candidate_0136.yaml',
    ]


def source_identity(root):
    files = source_files(root)
    return hashlib.sha256(
        b''.join(str(p.relative_to(root)).encode() + p.read_bytes() for p in files)
    ).hexdigest()


def require_prerequisite(root, through, path, *, full_mission=False):
    if path is None:
        raise RuntimeError('Active parking requires predecessor PASS evidence')
    proof = yaml.safe_load(Path(path).read_text())
    expected = 'active_full' if full_mission else STAGES[through]
    if (
        proof.get('status') != 'PASS'
        or proof.get('stage') not in (expected, 'active_full')
        or proof.get('source_identity') != source_identity(root)
    ):
        raise RuntimeError('Missing current-source predecessor PASS: ' + expected)
    return proof


def error_metrics(values):
    a = np.asarray(values, dtype=float)
    return (
        {'rmse': float(np.sqrt(np.mean(a * a))), 'max_abs': float(np.max(np.abs(a)))}
        if len(a)
        else {}
    )


def analyze(root, folder, stage):
    report = yaml.safe_load((folder / 'result.yaml').read_text())
    if not (folder / 'nmpc_summary.yaml').exists():
        return {
            'stage': stage,
            'status': 'FAILED',
            'evidence': str(folder),
            'error': report.get('error', 'Parking stopped before NMPC initialization'),
            'cleanup_errors': report.get('cleanup_errors', []),
            'checks': {'nmpc_initialized': False},
        }
    summary = yaml.safe_load((folder / 'nmpc_summary.yaml').read_text())
    rows = list(csv.DictReader((folder / 'parking_control.csv').open()))
    telemetry = list(csv.DictReader((folder / 'telemetry.csv').open()))
    predictions = [
        json.loads(line)
        for line in (folder / 'parking_predictions.jsonl').read_text().splitlines()
    ]
    motion = [r for r in rows if r['phase'] == 'FOLLOW']
    segments = sorted({int(r['segment_id']) for r in motion})
    expected = list(range(4 if stage in ('shadow', 'active_full') else STAGES.index(stage)))
    mismatch = sum(
        any(p['segment_id'] != r['segment_id'] for p in r.get('reference', []))
        for r in predictions
    )
    sign_errors = sum(
        any(p['v'] * p['direction'] < -1e-8 for p in r.get('reference', [])) for r in predictions
    )
    predicted_sign_errors = sum(
        any(x[3] * r['reference'][0]['direction'] < -1e-5 for x in r.get('states', [])[1:])
        for r in predictions
        if r.get('reference')
    )
    gear_mismatch = sum(int(r['gear']) != int(r['direction']) for r in motion)
    numerical_failures = sum(bool(r.get('failure')) for r in predictions)
    cusp_checks = {}
    for sid in expected:
        near = [
            r
            for r in rows
            if int(r['segment_id']) == sid
            and r['distance_to_cusp']
            and float(r['distance_to_cusp']) < 0.3
        ]
        if near:
            cusp_checks[sid] = {
                'terminal_reference_zero': all(float(r['terminal_v_ref']) == 0 for r in near),
                'min_predicted_terminal_speed': min(
                    abs(float(r['predicted_terminal_v'])) for r in near
                ),
            }
    reverse_sign = []
    for a, b in zip(rows, rows[1:]):
        dt = float(b['sim_time']) - float(a['sim_time'])
        if (
            a['phase'] == b['phase'] == 'FOLLOW'
            and a['segment_id'] == b['segment_id']
            and int(a['direction']) == -1
            and abs(float(a['v'])) > 0.2
            and abs(float(a['applied_delta'])) > 0.05
            and 0 < dt <= 0.2
        ):
            dyaw = math.atan2(
                math.sin(float(b['yaw']) - float(a['yaw'])),
                math.cos(float(b['yaw']) - float(a['yaw'])),
            )
            if abs(dyaw) > 1e-5:
                reverse_sign.append(dyaw * float(a['v']) * float(a['applied_delta']) > 0)
    reverse_ok = len(reverse_sign) >= 10 and sum(reverse_sign) / len(reverse_sign) >= 0.95
    checks = {
        'no_runtime_error': not report.get('error') and not report.get('cleanup_errors'),
        'current_source': source_identity(root) == source_identity(folder / 'nmpc_source'),
        'collision_zero': report.get('collision_count') == 0,
        'solve_success': summary['success'] > 0
        and summary['failures'] == 0
        and numerical_failures == 0,
        'expected_segments': segments == expected,
        'segment_mismatch_zero': mismatch == 0,
        'reference_sign_pass': sign_errors == predicted_sign_errors == 0,
        'gear_mismatch_zero': gear_mismatch == 0,
        'solver_timing': summary.get('timing_ms', {}).get('p95', math.inf) < 50
        and summary.get('timing_ms', {}).get('max', math.inf) < 100,
        'cusp_horizons': all(
            v['terminal_reference_zero'] and v['min_predicted_terminal_speed'] < 0.1
            for v in cusp_checks.values()
        ),
        'lease_fault_zero': not report.get('parking_lease_fault'),
        'clearance': report.get('minimum_clearance_m', 0) > 0.50,
    }
    if stage in ('shadow', 'active_full'):
        checks.update(
            parked=report.get('PARKING_DRIVE') == 'SUCCESS' and report.get('state') == 'PARKED',
            three_cusps=len(report.get('GEAR_CHANGES', [])) == 3,
            reverse_steering=reverse_ok,
            final_position=report.get('PARKING_FINAL_POSITION_ERROR', math.inf) <= 0.25,
            final_yaw=report.get('PARKING_FINAL_YAW_ERROR', math.inf) <= 1.0,
            final_speed=report.get('final_speed_mps', math.inf) <= 0.05,
            final_hold=report.get('stable_goal_hold_s', 0) >= 1.0,
        )
    else:
        checks['stage_stop'] = (
            report.get('PARKING_STAGE') == 'STOPPED_AT_CUSP'
            and report.get('stage_stop_speed', 1) < 0.08
        )
        if len(expected) > 1:
            checks['reverse_steering'] = reverse_ok
    changes = report.get('GEAR_CHANGES', [])
    checks['gear_safety'] = all(
        e['speed_mps'] < 0.08 and e['confirmed_hold_s'] >= 0.2 for e in changes
    )
    if stage != 'shadow':
        pub = list(csv.DictReader((folder / 'parking_publications.csv').open()))
        checks['exclusive_publication'] = bool(pub) and all(
            int(r['road_publishers']) == 0 and int(r['parking_publishers']) == 1 for r in pub
        )
        checks['publication_lease'] = all(
            r['status'] in ('APPLIED', 'INVALIDATED')
            and (r['status'] != 'APPLIED' or float(r['command_age']) <= 0.15)
            for r in pub
        )
    else:
        checks['shadow_no_actual_output'] = summary['nmpc_actual_publications'] == 0
    metrics = {}
    for sid in segments:
        selected = [r for r in motion if int(r['segment_id']) == sid]
        metrics[sid] = {
            key: error_metrics([float(r[col]) for r in selected])
            for key, col in (('cte_m', 'e_y'), ('yaw_rad', 'e_psi'), ('velocity_mps', 'e_v'))
        }
        metrics[sid]['time_s'] = float(selected[-1]['sim_time']) - float(selected[0]['sim_time'])
    jerk, moving_jerk, steer_rate = [], [], []
    for a, b in zip(rows, rows[1:]):
        dt = float(b['sim_time']) - float(a['sim_time'])
        if 0 < dt <= 0.2:
            j = (float(b['applied_a']) - float(a['applied_a'])) / dt
            jerk.append(j)
            if max(abs(float(a['v'])), abs(float(b['v']))) > 0.1:
                moving_jerk.append(j)
            steer_rate.append((float(b['applied_delta']) - float(a['applied_delta'])) / dt)
    return {
        'stage': stage,
        'status': 'PASS' if all(checks.values()) else 'FAILED',
        'source_identity': source_identity(folder / 'nmpc_source'),
        'evidence': str(folder),
        'checks': checks,
        'solver': summary,
        'segment_metrics': metrics,
        'cusp_horizons': cusp_checks,
        'reverse_steering': {'samples': len(reverse_sign), 'sign_matches': sum(reverse_sign)},
        'comfort': {
            'acceleration': error_metrics([float(r['applied_a']) for r in rows]),
            'jerk': error_metrics(jerk),
            'moving_jerk': error_metrics(moving_jerk),
            'steering': error_metrics([float(r['applied_delta']) for r in rows]),
            'steering_rate': error_metrics(steer_rate),
        },
        'total_parking_time_s': float(telemetry[-1]['time_s']) - float(telemetry[0]['time_s']),
        'gear_changes': changes,
        'final': {
            k: report.get(k)
            for k in (
                'PARKING_FINAL_POSITION_ERROR',
                'PARKING_FINAL_YAW_ERROR',
                'final_speed_mps',
                'stable_goal_hold_s',
                'minimum_clearance_m',
                'collision_count',
            )
        },
    }
