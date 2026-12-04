"""Read one full run; write independent strict acceptance in a new directory."""

from collections import Counter
import csv
from datetime import datetime, timezone
import json
import math
from pathlib import PurePosixPath
import re

import numpy as np
import yaml

from analyze_nmpc_active import analyze as analyze_road  # noqa: E402,I100
from nmpc_parking_validation import analyze as analyze_parking  # noqa: E402,I100
from nmpc_parking_validation import error_metrics  # noqa: E402,I100
from nmpc_source_identity import verify_snapshot  # noqa: E402,I100
from project_support.nmpc.evidence import statistics  # noqa: E402,I100


def read_csv(path):
    with path.open() as stream:
        return list(csv.DictReader(stream))


def nonfinite(rows):
    counts = {'NaN': 0, 'Inf': 0}
    for row in rows:
        for value in row.values():
            try:
                value = float(value)
            except (ValueError, TypeError):
                continue
            counts['NaN'] += int(math.isnan(value))
            counts['Inf'] += int(math.isinf(value))
    return counts


def road_source_receipt(full, road_summary, replay):
    """Resolve archived receipt labels without opening the original absolute paths."""
    recorded = yaml.safe_load((full / 'metadata.yaml').read_text())['source_sha256']
    if not isinstance(recorded, dict) or recorded != road_summary['metadata']['source_sha256']:
        raise ValueError('Road metadata and final summary have different source receipts')
    labels = [PurePosixPath(label) for label in recorded]
    anchors = [p for p in labels if p.parts[-2:] == ('scripts', 'run_nmpc_active.py')]
    if len(anchors) != 1:
        raise ValueError('Road source receipt lacks a unique runner path')
    base = anchors[0].parents[1]
    relative = {p.relative_to(base).as_posix(): recorded[str(p)] for p in labels}
    if len(relative) != len(recorded):
        raise ValueError('Duplicate Road source receipt labels')
    return verify_snapshot(full / 'source', relative, allow_absent_python=replay)


def audit_mission(root, folder, full, mission, *, replay):
    """Read the road, parking and passive observer streams of one mission."""
    validation = yaml.safe_load((full / 'validation.yaml').read_text())
    mission_report = yaml.safe_load((mission / 'result.yaml').read_text())
    parking_result, = (mission / 'parking').glob('*/result.yaml')
    parking = parking_result.parent
    parking_report = yaml.safe_load((parking / 'result.yaml').read_text())
    road_analysis = analyze_road(full)
    road_receipt = road_source_receipt(full, road_analysis['summary'], replay)
    road_analysis['source_receipt'] = road_receipt
    parking_analysis = analyze_parking(root, parking, 'active_full', replay=replay)
    if 'solver' not in parking_analysis:
        raise ValueError(f"Parking evidence incomplete: {parking_analysis.get('error', parking)}")
    road_rows = read_csv(full / 'control.csv')
    road_solves = [r for r in road_rows if r['solve_attempted'] == 'True']
    road_driving = [r for r in road_rows if r['published'] == 'True']
    if not road_solves or not road_driving:
        raise ValueError('No observed Road solves or command publications')
    parking_rows = read_csv(parking / 'parking_control.csv')
    parking_motion = [r for r in parking_rows if r['phase'] == 'FOLLOW']
    parking_predictions = [json.loads(line) for line in
                           (parking / 'parking_predictions.jsonl').read_text().splitlines()]
    times = [float(r['solve_time_ms']) for r in road_solves + parking_rows]
    parking_failed = [r for r in parking_predictions if r.get('failure')]
    times += [float(r['solve_time_ms']) for r in parking_failed
              if r.get('solve_time_ms') is not None]
    success = sum(r['success'] == 'True' for r in road_solves) + len(parking_rows)
    finite = nonfinite(road_rows + parking_rows)
    statuses = Counter(r['status'] for r in road_rows)
    road_summary = road_analysis['summary']
    recorded_cte_max = road_summary['tracking']['e_y']['max_abs']
    observed_cte_max = max(abs(float(row['e_y'])) for row in road_driving)
    signal = mission_report['signal']
    signal_keys = ('status', 'stop_speed_mps', 'stop_line_remaining_m', 'stable_stop_s',
                   'restart_latency_s', 'planned_stop_verified', 'stop_constraint_removed',
                   'red_overshoot', 'stop_line_crossing_green', 'signal_2395_green_pass',
                   'minimum_red_stop_line_distance_m', 'green_transition_time', 'restart_time')
    parking_gaps = [float(b['wall_time']) - float(a['wall_time'])
                    for a, b in zip(parking_rows, parking_rows[1:])
                    if a['phase'] == b['phase'] == 'FOLLOW'
                    and a['segment_id'] == b['segment_id']]
    missed = sum(max(0, int(gap / .1) - 1) for gap in parking_gaps if gap > .15)
    lo, hi = float(road_rows[0]['sim_time']), float(road_rows[-1]['sim_time'])
    observed = [json.loads(line) for line in
                (folder / 'ownership_observer.jsonl').read_text().splitlines()]
    observed = [r for r in observed if lo <= r['sim'] <= hi]
    overlap = sum(b['messages']['road'] > a['messages']['road']
                  and b['messages']['parking_movement'] > a['messages']['parking_movement']
                  for a, b in zip(observed, observed[1:]))
    road_observed = [r for r in observed if r['phase'] == 'ROAD_DRIVING'
                     and float(road_solves[0]['sim_time']) <= r['sim']
                     <= float(road_solves[-1]['sim_time'])]
    park_observed = [r for r in observed if r['phase'] == 'PARKING']
    if len(road_observed) < 2 or len(park_observed) < 2:
        raise ValueError('Insufficient observer samples in Road or Parking for handoff')
    road_parking_messages = (max(r['messages']['parking'] for r in road_observed)
                             - min(r['messages']['parking'] for r in road_observed))
    parking_road_messages = (max(r['messages']['road'] for r in park_observed)
                             - min(r['messages']['road'] for r in park_observed))
    road_stock_forwarded = (max(int(r['router_stock_forwarded']) for r in road_driving)
                            - min(int(r['router_stock_forwarded']) for r in road_driving))
    stale = sum('STALE' in r['status'] or 'stale' in r['failure'].lower() for r in road_rows)
    geometry = yaml.safe_load((parking / 'nmpc_actuator_geometry.yaml').read_text())
    checks = {
        'full_success': validation['stage'] == 'FULL' and validation['status'] == 'PASS'
        and mission_report['status'] == 'SUCCESS' and not validation['cleanup_errors'],
        'road_nmpc': mission_report['controller_mode'] == 'nmpc_active',
        'parking_nmpc': parking_analysis['solver']['mode'] == 'nmpc_parking_active',
        'parking_strict_acceptance': parking_analysis['status'] == 'PASS',
        'road_no_failure': not road_analysis['summary']['failure'],
        'road_source_receipt': not road_receipt['problems'],
        'road_counts_match_raw': (road_summary['publications'] == len(road_driving)
                                  and road_summary['solves'] == len(road_solves)
                                  and road_summary['successes'] == sum(
                                      row['success'] == 'True' for row in road_solves)),
        'road_tracking_guard_matches_raw': math.isclose(
            recorded_cte_max, observed_cte_max, rel_tol=1e-12, abs_tol=1e-12),
        'invalid_reference_zero': statuses['INVALID_REFERENCE'] == 0,
        'planning_stale_zero': stale == 0
        and not mission_report.get('trajectory_stale_diagnostics'),
        'reference_conversion_errors_zero': not mission_report['telemetry']['reference_errors'],
        'finite_telemetry': finite == {'NaN': 0, 'Inf': 0},
        'all_solves_successful': success == len(times) and not parking_failed,
        'solver_p95': float(np.percentile(times, 95)) < 50,
        'solver_100ms_overruns_zero': max(times) < 100,
        'signal_stop_restart': signal['planned_stop_verified']
        and signal['stop_constraint_removed'] and signal['stable_stop_s'] >= 2
        and signal['restart_time'] > signal['green_transition_time'],
        'signals_no_red_crossing': not signal['red_overshoot']
        and signal['minimum_red_stop_line_distance_m'] > 0
        and signal['stop_line_crossing_green'] and signal['signal_2395_green_pass'],
        'road_single_nmpc_publisher': all(
            int(r['nmpc_publisher_count']) == 1 and int(r['stock_publisher_count']) == 0
            for r in road_driving),
        'road_parking_output_zero': road_parking_messages == 0,
        'road_stock_output_zero': road_stock_forwarded == 0,
        'parking_road_output_zero': parking_road_messages == 0,
        'parking_road_publisher_zero': all(not r['publishers']['road'] for r in park_observed),
        'no_ownership_conflict': road_analysis['ownership_conflicts'] == overlap == 0,
        'collision_zero': not validation['collisions'] and not mission_report['collisions']
        and parking_report['collision_count'] == 0,
        'handoff_stopped_and_cleaned': abs(parking_report['handoff']['speed_mps']) < .05
        and parking_report['handoff']['road_cleanup_complete'],
    }
    report = {
        'evidence_kind': 'historical_replay' if replay else 'live',
        'status': 'PASS' if all(checks.values()) else 'FAILED',
        'checks': checks,
        'evidence': {'full': str(full), 'main': str(mission), 'parking': str(parking)},
        'signal': {k: signal[k] for k in signal_keys},
        'signal_crossings': validation['signal_crossings'],
        'handoff': parking_report['handoff'],
        'parking_acquisition': parking_report['parking_acquisition'],
        'parking': parking_analysis,
        'parking_tracking': {key: error_metrics([float(r[col]) for r in parking_motion])
                             for key, col in (('cte_m', 'e_y'), ('yaw_rad', 'e_psi'),
                                              ('velocity_mps', 'e_v'))},
        'parking_geometry': geometry,
        'road': road_analysis,
        'solver_overall': {'total': len(times), 'success': success,
                           'failed': len(times) - success, 'timing_ms': statistics(times),
                           'over_100ms': sum(t > 100 for t in times),
                           'infeasible': sum('INFEASIBLE' in r['status'] for r in road_solves)
                           + sum('INFEASIBLE' in str(r.get('solver_status'))
                                 for r in parking_failed), **finite},
        'scheduling': {'road_missed_cycles': road_analysis['summary']['missed_cycles'],
                       'road_cycle_overruns': road_analysis['summary']['period_overruns'],
                       'parking_follow_missed_cycles_derived': missed,
                       'parking_follow_solve_gap_ms': statistics([g * 1000 for g in parking_gaps]),
                       'definition': 'Parking: same FOLLOW segment monotonic solve gaps >150 ms; '
                       'floor(gap/100 ms)-1. Supervisor/segment transitions excluded. '
                       'Parking total computation-cycle duration is not directly instrumented.'},
        'planning': {'stale_events': stale,
                     'max_receipt_age_s': max(float(r['reference_receipt_age_s'])
                                              for r in road_solves),
                     'max_header_age_s': max(float(r['reference_header_age_s'])
                                             for r in road_solves)},
        'ownership_observer': {'samples': len(observed), 'sim_range': [lo, hi],
                               'overlap_intervals': overlap,
                               'parking_messages_during_road': road_parking_messages,
                               'road_messages_during_parking': parking_road_messages,
                               'stock_forwarded_during_road': road_stock_forwarded,
                               'note': 'The shared parking supervisor endpoint is registered '
                               'while waiting for handoff; its road-phase message count is zero.'},
    }
    add_handoff_checks(report, full, mission, folder, road_rows)
    report['status'] = 'PASS' if all(report['checks'].values()) else 'FAILED'
    return report


def add_handoff_checks(report, full, mission, folder, controls):
    """Check stopped release, acquisition and command ordering independently."""
    ownership = yaml.safe_load((full / 'controller_ownership.yaml').read_text())
    releases = [e for e in ownership['events'] if e['action'] == 'RELEASED']
    if len(releases) != 1:
        raise ValueError(f'Expected one Road ownership release, found {len(releases)}')
    release = releases[0]
    events = [json.loads(line) for line in
              (folder / 'handoff_events.jsonl').read_text().splitlines()]
    states = [e for e in events if e['kind'] == 'odometry']
    graphs = [json.loads(line) for line in
              (folder / 'ownership_observer.jsonl').read_text().splitlines()]
    released_at = release['wall_time']
    prior = [e for e in states if e['epoch'] <= released_at]
    if not prior:
        raise ValueError('No odometry evidence before Road ownership release')
    state = prior[-1]
    stable = []
    for row in reversed(prior):
        if abs(row['state']['speed_mps']) > .05:
            break
        stable.append(row)
    if not stable:
        raise ValueError('No observed standstill at Road ownership release')
    hold_sim = stable[0]['state']['stamp'] - stable[-1]['state']['stamp']
    gaps = [b['state']['stamp'] - a['state']['stamp']
            for a, b in zip(reversed(stable), list(reversed(stable))[1:])]
    published = [r for r in controls if r['published'] == 'True']
    release_rows = [r for r in controls if r['status'] == 'NMPC_ROAD_RELEASED']
    if not published or not release_rows:
        raise ValueError('Missing Road command publication or release record')
    last, first_release = published[-1], release_rows[0]
    acquired_at = report['parking_acquisition']['wall_time']
    prior = [e for e in states if e['epoch'] <= acquired_at]
    if not prior:
        raise ValueError('Missing odometry before Parking ownership acquisition')
    acquired_state = prior[-1]
    movement = [e for e in events if e['kind'] == 'parking_command' and e['command'][0] > 0]
    removals = [g for g in graphs if g['epoch'] >= released_at and not g['publishers']['road']]
    if not movement or not removals:
        raise ValueError('Missing parking movement or Road publisher removal evidence')
    first_move, removed = movement[0], removals[0]
    road_after = [e for e in events if e['kind'] == 'road_command' and e['epoch'] >= acquired_at]
    premature_movement = [e for e in movement if e['epoch'] <= released_at]
    manager = (mission / 'mission/road.log').read_text()
    holds = [line for line in manager.splitlines() if 'Goal held:' in line]
    if len(holds) != 1:
        raise ValueError(f'Expected one Main goal hold record, found {len(holds)}')
    goal_line = holds[0]
    match = re.search(r'hold=([0-9.]+) s', goal_line)
    if match is None:
        raise ValueError('Main goal hold duration missing from road.log')
    manager_hold = float(match.group(1))
    rejects = [e['diagnostic'] for e in events if e['kind'] == 'rejection'
               and released_at - 5 <= e['epoch'] <= acquired_at + 5]
    strict = {
        'road_release_event': release,
        'road_release_speed_mps': state['state']['speed_mps'],
        'release_state_age_s': released_at - state['epoch'],
        'release_state_stamp_s': state['state']['stamp'],
        'stable_stop_duration_sim_s': hold_sim,
        'stable_stop_duration_wall_s': stable[0]['epoch'] - stable[-1]['epoch'],
        'stable_stop_max_sample_gap_s': max(gaps, default=0),
        'manager_stable_hold_s': manager_hold,
        'manager_goal_line': goal_line,
        'last_road_publication': last,
        'first_released_control_row': first_release,
        'publisher_removal_completed_by_epoch_s': released_at,
        'publisher_removal_graph_observed_epoch_s': removed['epoch'],
        'parking_acquisition_epoch_s': acquired_at,
        'parking_acquisition_speed_mps': acquired_state['state']['speed_mps'],
        'acquisition_state_age_s': acquired_at - acquired_state['epoch'],
        'parking_first_movement_epoch_s': first_move['epoch'],
        'parking_first_movement': first_move,
        'command_overlap_count': len(road_after) + len(premature_movement),
        'road_messages_after_parking_acquisition': len(road_after),
        'guard_rejections': rejects,
        'timestamp_utc': {name: datetime.fromtimestamp(value, timezone.utc).isoformat()
                          for name, value in [('road_release', released_at),
                                              ('parking_acquisition', acquired_at),
                                              ('parking_first_movement', first_move['epoch'])]},
        'measurement_note': 'Speed is latest passive odometry received before the event; '
        'reported receipt ages bound sampling uncertainty. Road release event is emitted '
        'after destroy_publisher returns, so removal completed no later than its timestamp. '
        'First parking movement timestamp is the passive DDS receipt time.'}
    checks = {
        'strict_road_release_speed': abs(state['state']['speed_mps']) <= .05,
        'strict_stable_stop_before_release': hold_sim >= 1 and manager_hold >= 1,
        'continuous_stop_samples': bool(gaps) and all(0 < gap <= .101 for gap in gaps),
        'fresh_release_and_acquisition_samples': strict['release_state_age_s'] < .1
        and strict['acquisition_state_age_s'] < .1,
        'strict_ownership_order': released_at < acquired_at < first_move['epoch'],
        'strict_no_command_overlap': strict['command_overlap_count'] == 0,
    }
    checks['strict_acquisition_speed'] = abs(strict['parking_acquisition_speed_mps']) <= .05
    checks['no_handoff_rejections'] = not rejects
    report['strict_handoff'] = strict
    report['checks'].update(checks)
