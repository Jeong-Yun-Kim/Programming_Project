#!/usr/bin/env python3
"""Create additional measured parking/cusp metrics without changing run evidence."""

import argparse
import csv
from datetime import datetime, timezone
import json
import math
from pathlib import Path
import sys

import numpy as np
import yaml

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / 'ros2_ws/src/project_support'))
from nmpc_parking_validation import analyze, STAGES  # noqa: E402,I100


def model_point_metrics(rows, rear_offset):
    """Compare both model points with the same measured finite-difference method."""
    samples = {}
    for a, b in zip(rows, rows[1:]):
        dt = float(b['sim_time']) - float(a['sim_time'])
        if not (
            a['phase'] == b['phase'] == 'FOLLOW'
            and a['segment_id'] == b['segment_id']
            and 0 < dt <= 0.2
        ):
            continue
        yaw = float(a['yaw'])
        turn = math.atan2(math.sin(float(b['yaw']) - yaw), math.cos(float(b['yaw']) - yaw))
        yaw += turn / 2
        rate = turn / dt
        v = (float(a['v']) + float(b['v'])) / 2
        if abs(v) <= 0.2 or abs(rate) <= 0.02:
            continue
        vx = (float(b['x']) - float(a['x'])) / dt
        vy = (float(b['y']) - float(a['y'])) / dt
        lateral = -math.sin(yaw) * vx + math.cos(yaw) * vy
        longitudinal = math.cos(yaw) * vx + math.sin(yaw) * vy - v
        samples.setdefault(int(a['segment_id']), []).append(
            (lateral, lateral - rear_offset * rate, longitudinal, rate)
        )
    report = {}
    for sid, values in samples.items():
        data = np.array(values)
        report[sid] = {
            'samples': len(values),
            'actor_origin_lateral_residual_rms_mps': float(np.sqrt(np.mean(data[:, 0] ** 2))),
            'rear_axle_lateral_residual_rms_mps': float(np.sqrt(np.mean(data[:, 1] ** 2))),
            'actor_origin_planar_residual_rms_mps': float(
                np.sqrt(np.mean(data[:, 0] ** 2 + data[:, 2] ** 2))
            ),
            'rear_axle_planar_residual_rms_mps': float(
                np.sqrt(np.mean(data[:, 1] ** 2 + data[:, 2] ** 2))
            ),
            'fitted_rear_offset_m': float(data[:, 0] @ data[:, 3] / (data[:, 3] @ data[:, 3])),
        }
    return report


def metrics(folder):
    """Read complete or failed runs and retain the physical result's status."""
    result = yaml.safe_load((folder / 'result.yaml').read_text())
    rows = list(csv.DictReader((folder / 'parking_control.csv').open()))
    telemetry = list(csv.DictReader((folder / 'telemetry.csv').open()))
    predictions = [
        json.loads(line)
        for line in (folder / 'parking_predictions.jsonl').read_text().splitlines()
    ]
    attempted_times = [float(r['solve_time_ms']) for r in rows]
    attempted_times += [
        r['solve_time_ms']
        for r in predictions
        if r.get('failure')
        and r.get('solver_status') != 'SUCCESS'
        and r.get('solve_time_ms') is not None
    ]
    cusps = []
    for cusp in result.get('cusps', []):
        x, y, yaw = cusp['pose']
        old, new = cusp['from_segment'], cusp['to_segment']
        approach = [
            r
            for r in telemetry
            if int(r['segment']) == old and math.hypot(float(r['x']) - x, float(r['y']) - y) < 1.5
        ]
        hold = [
            r for r in telemetry if int(r['segment']) == new and r['phase'] in ('BRAKE', 'SHIFT')
        ]
        shift = next((r for r in hold if r['phase'] == 'SHIFT'), None)
        stopped = []
        for r in hold:
            if shift and float(r['time_s']) > float(shift['time_s']):
                break
            if float(r['speed_mps']) < 0.08:
                stopped.append(r)
            else:
                stopped = []
        request = next((g for g in result.get('gear_requests', []) if g['segment'] == new), None)
        confirmed = next((g for g in result.get('GEAR_CHANGES', []) if g['segment'] == new), None)
        overshoot = [
            cusp['from_direction']
            * ((float(r['x']) - x) * math.cos(yaw) + (float(r['y']) - y) * math.sin(yaw))
            for r in approach + hold
        ]
        cusps.append(
            {
                'from_segment': old,
                'to_segment': new,
                'approach_max_speed_mps': max(
                    (float(r['speed_mps']) for r in approach), default=None
                ),
                'stop_confirmation_speed_mps': float(shift['speed_mps']) if shift else None,
                'observed_continuous_stop_s': (
                    float(shift['time_s']) - float(stopped[0]['time_s'])
                    if shift and stopped
                    else None
                ),
                'requested_gear': request['to_gear'] if request else None,
                'gear_request_sim_time': request['time_s'] if request else None,
                'confirmed_actual_gear': confirmed['to_gear'] if confirmed else None,
                'release_sim_time': confirmed['time_s'] if confirmed else None,
                'gear_confirmation_hold_s': confirmed['confirmed_hold_s'] if confirmed else None,
                'overshoot_past_cusp_m': max(0.0, max(overshoot)) if overshoot else None,
                'closest_approach_along_tangent_m': max(overshoot) if overshoot else None,
            }
        )
    aggregate = {}
    follow = [r for r in rows if r['phase'] == 'FOLLOW']
    for key in ('e_y', 'e_psi', 'e_v'):
        values = np.array([float(r[key]) for r in follow])
        aggregate[key] = (
            {'rmse': float(np.sqrt(np.mean(values**2))), 'max_abs': float(np.max(np.abs(values)))}
            if len(values)
            else {}
        )
    final_horizons = [
        r for r in predictions if r.get('reference') and r['reference'][-1]['is_final_goal']
    ]
    times = np.array(attempted_times)
    rear_offset = result['vehicle']['rear_offset']
    geometry_path = folder / 'nmpc_actuator_geometry.yaml'
    geometry = yaml.safe_load(geometry_path.read_text()) if geometry_path.exists() else {}
    corridor = [
        float(r['corridor_error'])
        if r.get('corridor_error')
        else math.hypot(
            float(r['x']) - float(r['reference_x']), float(r['y']) - float(r['reference_y'])
        )
        for r in follow
    ]
    publication = {}
    publication_path = folder / 'parking_publications.csv'
    if publication_path.exists():
        sent = list(csv.DictReader(publication_path.open()))
        gaps = [float(b['wall_time']) - float(a['wall_time']) for a, b in zip(sent, sent[1:])]
        applied = [r for r in sent if r['status'] == 'APPLIED']
        publication = {
            'records': len(sent),
            'max_gap_s': max(gaps) if gaps else None,
            'gaps_over_100ms': sum(dt > 0.1 for dt in gaps),
            'max_applied_command_age_s': max(
                (float(r['command_age']) for r in applied), default=None
            ),
            'max_applied_state_age_s': max((float(r['state_age']) for r in applied), default=None),
            'ownership_conflict_samples': sum(
                int(r['road_publishers']) != 0 or int(r['parking_publishers']) != 1 for r in sent
            ),
        }
    return {
        'source': str(folder),
        'physical_status': result.get('PARKING_DRIVE'),
        'error': result.get('error'),
        'aggregate_follow_tracking': aggregate,
        'publication': publication,
        'tracking_reference_point': 'actor_origin',
        'corridor_threshold_m': 0.6,
        'max_logged_corridor_error_m': max(corridor) if corridor else None,
        'corridor_guard_triggered': 'corridor' in str(result.get('error', '')).lower(),
        'model_residual_method': 'same-segment moving/turning midpoint finite differences',
        'model_point_residuals': model_point_metrics(rows, rear_offset),
        'rear_offset_m': rear_offset,
        'adapter_rear_offset_m': geometry.get('rear_offset_m'),
        'adapter_geometry_matches_measured_vehicle': (
            geometry['rear_offset_m'] == rear_offset if 'rear_offset_m' in geometry else None
        ),
        'additional_solves_before_nominal_sim_period': sum(
            0 < float(b['sim_time']) - float(a['sim_time']) < 0.099
            and a['phase'] == b['phase']
            and a['segment_id'] == b['segment_id']
            for a, b in zip(rows, rows[1:])
        ),
        'cusps': cusps,
        'all_attempt_timing_ms': {
            'count': len(times),
            'mean': float(np.mean(times)),
            'median': float(np.median(times)),
            'p95': float(np.percentile(times, 95)),
            'max': float(np.max(times)),
            'overruns': int(sum(times > 100)),
        }
        if len(times)
        else {},
        'final_goal_horizon_samples': len(final_horizons),
        'final_goal_terminal_zero': bool(final_horizons)
        and all(r['reference'][-1]['v'] == 0 for r in final_horizons),
        'source_config_hashes': result.get('source_sha256'),
    }


def replay_stage(root, stage_run, stage):
    """Reconcile a standalone stage's original approval with its raw parking evidence."""
    verdict = {'stage': stage, 'evidence_kind': 'historical_replay', 'status': 'INCOMPLETE',
               'original_status': None, 'recomputed_status': None}
    original = stage_run / 'validation.yaml'
    if not original.is_file():
        verdict['reason'] = 'Missing stage validation.yaml'
        return verdict
    recorded = yaml.safe_load(original.read_text())
    if not isinstance(recorded, dict) or recorded.get('stage') != stage:
        raise ValueError('Original validation does not identify the supplied stage')
    if recorded.get('evidence_kind') == 'historical_replay':
        raise ValueError('Supply the original stage directory')
    original_status = recorded.get('status')
    checks = recorded.get('checks', {})
    if not isinstance(checks, dict):
        raise ValueError('Malformed checks in original stage validation')
    verdict.update(original_status=original_status, original_error=recorded.get('error'),
                   original_failed_checks=[k for k, v in checks.items() if v is False])
    if original_status not in ('PASS', 'FAILED'):
        verdict['reason'] = 'Stage has no terminal verdict'
        return verdict
    verdict['status'] = 'FAILED'
    raw = list((stage_run / 'parking').glob('*/result.yaml'))
    if len(raw) != 1 or Path(recorded.get('evidence') or '').name != raw[0].parent.name:
        verdict['reason'] = 'Missing or mismatched raw parking run'
        return verdict
    audit = analyze(root, raw[0].parent, stage, replay=True)
    verdict.update(recomputed_status=audit['status'], audit=audit)
    if (original_status == audit['status'] == 'PASS'
            and checks and all(v is True for v in checks.values())
            and recorded.get('child_returncode') == 0):
        verdict['status'] = 'PASS'
    return verdict


def main(argv=None):
    """Write a new timestamped analysis directory for the supplied parking run."""
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('parking_evidence', type=Path)
    parser.add_argument('--stage', choices=STAGES,
                        help='Replay a stage directory containing its original validation.yaml')
    parser.add_argument('--output', type=Path, help='New directory outside the input recording')
    args = parser.parse_args(argv)
    source = args.parking_evidence.resolve()
    if not source.is_dir() or (args.stage and not args.output):
        parser.error('Supply an existing input directory and --output for stage replay')
    folder = (
        ROOT / 'results/nmpc_parking/analysis'
        / datetime.now(timezone.utc).strftime('%Y%m%dT%H%M%S_%fZ')
    )
    if args.output:
        folder = args.output.resolve()
    if folder.exists() or folder.is_relative_to(source) or source.is_relative_to(folder):
        parser.error('--output must be a new directory outside the recording')
    folder.mkdir(parents=True, exist_ok=False)
    if args.stage:
        try:
            report = replay_stage(ROOT, source, args.stage)
        except (OSError, ValueError, TypeError, LookupError, yaml.YAMLError) as error:
            report = {'status': 'FAILED', 'evidence_kind': 'historical_replay',
                      'error': str(error)}
        output = folder / 'summary.yaml'
    else:
        report = metrics(source)
        output = folder / 'metrics.yaml'
    with output.open('x') as stream:
        yaml.safe_dump(report, stream, sort_keys=False)
    print(output)
    return 2 if args.stage and report['status'] != 'PASS' else 0


if __name__ == '__main__':
    raise SystemExit(main())
