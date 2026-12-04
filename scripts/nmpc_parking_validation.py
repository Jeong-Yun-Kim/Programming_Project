"""Evidence-based stage admission and parking NMPC acceptance/metrics."""

import csv
import json
import math
from pathlib import Path

import numpy as np
import yaml

from nmpc_source_identity import (  # noqa: I100
    identity_from_manifest,
    is_identity,
    receipt_digest,
    source_identity,
    source_manifest,
    verify_snapshot,
)


STAGES = ('shadow', 'active_segment0', 'active_segment01', 'active_segment012', 'active_full')
FULL_STAGES = ('shadow', 'active_full')
# Thresholds of the unchanged ParkingFollower supervisor / run_parking.py.
STOP_SPEED_MPS = 0.08
STOP_HOLD_S = 0.3
CONFIRM_HOLD_S = 0.2
CUSP_WINDOW_M = 0.3
CUSP_TERMINAL_SPEED_MPS = 0.1
SEGMENT_MOTION_M = 0.5
MOVING_SPEED_MPS = 0.05
TIME_EPS = 1e-6
__all__ = ['STAGES', 'analyze', 'cusp_evidence', 'error_metrics', 'require_prerequisite',
           'source_identity']


def require_prerequisite(root, through, path, *, full_mission=False):
    """
    Admit only a live PASS of the expected stage from the current parking source.

    A live ``active_full`` PASS of the same source intentionally supersedes
    every segment-limited stage (it executed all of their segments).
    """
    if path is None:
        raise RuntimeError('Active parking requires predecessor PASS evidence')
    expected = 'active_full' if full_mission else STAGES[through]
    try:
        proof = yaml.safe_load(Path(path).read_text())
    except (OSError, yaml.YAMLError) as error:
        raise RuntimeError('Unreadable predecessor PASS evidence for ' + expected) from error
    current = source_identity(root, 'parking')
    if (
        not isinstance(proof, dict)
        or proof.get('status') != 'PASS'
        or proof.get('evidence_kind') != 'live'
        or proof.get('stage') not in (expected, 'active_full')
        or not is_identity(proof.get('source_identity'), 'parking')
        or proof.get('source_identity') != current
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


def _number(value):
    """Float of a CSV/YAML value (may be non-finite); None when absent/unparseable."""
    try:
        return float(value)
    except (TypeError, ValueError):
        return None


def _finite(value):
    return value is not None and math.isfinite(value)


def _increasing(values):
    return all(_finite(v) for v in values) and all(b > a for a, b in zip(values, values[1:]))


def path_directions(path):
    """Motion-segment directions of the executed Hybrid A* path (supervisor split)."""
    from project_support.hybrid_astar_parking import split_directions

    return [int(segment[-1][3]) for segment in split_directions(path)]


def _typed_telemetry(rows):
    return [
        {
            'time_s': float(r['time_s']),
            'x': float(r['x']),
            'y': float(r['y']),
            'yaw': float(r['yaw']),
            'speed_mps': float(r['speed_mps']),
            'signed_speed_mps': float(r['signed_speed_mps']),
            'actual_gear': int(r['actual_gear']),
            'segment': int(r['segment']),
            'phase': r['phase'],
            'brake': float(r['brake']),
            'throttle': float(r['throttle']),
        }
        for r in rows
    ]


def _typed_control(rows):
    return [
        {
            'sim_time': float(r['sim_time']),
            'phase': r['phase'],
            'segment_id': int(r['segment_id']),
            'direction': int(r['direction']),
            'gear': int(r['gear']),
            'distance_to_cusp': _number(r['distance_to_cusp']) if r['distance_to_cusp'] else None,
            'terminal_v_ref': _number(r['terminal_v_ref']),
            'predicted_terminal_v': _number(r['predicted_terminal_v']),
        }
        for r in rows
    ]


def _horizon(ctl, sid, direction, upper):
    """Near-cusp NMPC samples of one cusp-ending segment."""
    seg = [r for r in ctl if r['segment_id'] == sid]
    follow = [r['sim_time'] for r in seg if r['phase'] == 'FOLLOW']
    near = [
        r for r in seg
        if _finite(r['distance_to_cusp']) and r['distance_to_cusp'] < CUSP_WINDOW_M
    ]
    times = [r['sim_time'] for r in near]
    finite = bool(seg) and all(
        _finite(r['distance_to_cusp']) and _finite(r['terminal_v_ref'])
        and _finite(r['predicted_terminal_v'])
        for r in seg
    )
    h = {
        'samples': len(near),
        'follow_samples': sum(r['phase'] == 'FOLLOW' for r in near),
        'direction': bool(near) and all(r['direction'] == direction for r in near),
        'finite': finite,
        'time': bool(near) and bool(follow) and _increasing(times)
        and times[0] >= follow[0] and times[-1] <= upper + TIME_EPS,
        'terminal_reference_zero': bool(near) and finite
        and all(r['terminal_v_ref'] == 0 for r in near),
        'min_predicted_terminal_speed': min(abs(r['predicted_terminal_v']) for r in near)
        if near and finite else None,
    }
    h['pass'] = bool(
        h['samples'] and h['follow_samples'] and h['direction'] and h['finite'] and h['time']
        and h['terminal_reference_zero']
        and h['min_predicted_terminal_speed'] < CUSP_TERMINAL_SPEED_MPS
    )
    return h


def _transition(segment, before, after, report, tel, ctl, actual, motion):
    """Measured stop -> request -> actual gear -> confirmation -> new-direction motion."""
    requests = [g for g in report.get('gear_requests') or [] if g.get('segment') == segment]
    confirmations = [c for c in report.get('GEAR_CHANGES') or [] if c.get('segment') == segment]
    d = {'segment': segment, 'from_gear': before, 'to_gear': after,
         'requests': len(requests), 'confirmations': len(confirmations)}
    if len(requests) != 1 or len(confirmations) != 1:
        d['pass'] = False
        return d
    request, confirmation = requests[0], confirmations[0]
    t_request, t_confirm = _number(request.get('time_s')), _number(confirmation.get('time_s'))
    if not (_finite(t_request) and _finite(t_confirm)):
        d['pass'] = False
        return d
    d.update(request_time_s=t_request, confirmation_time_s=t_confirm)
    d['request'] = (
        request.get('from_gear') == before and request.get('to_gear') == after
        and _number(request.get('speed_mps')) is not None
        and _number(request.get('speed_mps')) < STOP_SPEED_MPS
    )
    window = [r for r in tel
              if t_request - STOP_HOLD_S + 1e-3 <= r['time_s'] <= t_request + TIME_EPS]
    d['stop_samples'] = len(window)
    d['stopped_before_request'] = len(window) >= 3 and all(
        r['speed_mps'] < STOP_SPEED_MPS and r['brake'] >= 0.99 and r['throttle'] == 0
        and r['actual_gear'] == before and r['segment'] == segment
        and r['phase'] in ('BRAKE', 'SHIFT')
        for r in window
    )
    previous = [r['time_s'] for r in tel if r['segment'] == segment - 1 and r['phase'] == 'FOLLOW']
    shifted = [
        a for a in actual
        if a['from_gear'] == before and a['to_gear'] == after
        and t_request - TIME_EPS <= a['time_s'] <= t_confirm + TIME_EPS
    ]
    d['actual_gear_change'] = len(shifted) == 1 and (
        max(shifted[0]['speed_mps'], shifted[0]['previous_speed_mps']) < STOP_SPEED_MPS
        and shifted[0]['previous_brake'] >= 0.99
    )
    t_actual = shifted[0]['time_s'] if len(shifted) == 1 else math.nan
    d['actual_time_s'] = t_actual
    hold = _number(confirmation.get('confirmed_hold_s'))
    d['confirmation'] = bool(
        confirmation.get('from_gear') == before and confirmation.get('to_gear') == after
        and _finite(_number(confirmation.get('request_time_s')))
        and abs(_number(confirmation.get('request_time_s')) - t_request) <= TIME_EPS
        and _finite(hold) and hold >= CONFIRM_HOLD_S - TIME_EPS
        and _number(confirmation.get('speed_mps')) is not None
        and _number(confirmation.get('speed_mps')) < STOP_SPEED_MPS
        and t_confirm - t_actual >= CONFIRM_HOLD_S - TIME_EPS
    )
    tel_follow = [r for r in tel if r['segment'] == segment and r['phase'] == 'FOLLOW']
    ctl_follow = [r for r in ctl if r['segment_id'] == segment and r['phase'] == 'FOLLOW']
    d['motion_distance_m'] = motion['segment_motion_distance_m'].get(segment, 0.0)
    d['movement_after_confirmation'] = bool(
        tel_follow and ctl_follow
        and tel_follow[0]['time_s'] >= t_confirm - TIME_EPS
        and ctl_follow[0]['sim_time'] >= t_confirm - TIME_EPS
        and all(r['actual_gear'] == after for r in tel_follow)
        and all(r['gear'] == after and r['direction'] == after for r in ctl_follow)
        and any(r['signed_speed_mps'] * after > MOVING_SPEED_MPS for r in tel_follow)
        and d['motion_distance_m'] > SEGMENT_MOTION_M
    )
    # Previous segment FOLLOW ends before the stop window; then request,
    # actual change, confirmation and the first new-gear FOLLOW sample.
    left_previous = segment == 0 or bool(
        previous and window and previous[-1] < window[0]['time_s'])
    d['order'] = bool(
        left_previous
        and t_request <= t_actual <= t_confirm
        and tel_follow and tel_follow[0]['time_s'] >= t_confirm - TIME_EPS
    )
    d['pass'] = all(d[k] for k in (
        'request', 'stopped_before_request', 'actual_gear_change', 'confirmation',
        'movement_after_confirmation', 'order'))
    return d


def cusp_evidence(report, rows, telemetry, directions, stage):
    """
    Derive this stage's expected cusps from the actual path and prove each one.

    ``directions`` come from the executed path. Segments ``0..last`` are in the
    stage scope (``last`` is the final segment for shadow/active_full, else the
    stage's ``through`` segment). Every in-scope cusp-ending segment needs
    finite, same-direction, time-ordered near-cusp NMPC samples with a zero
    terminal reference and a near-zero predicted terminal speed. Every
    in-scope direction change needs, in order, a brake-held standstill, one
    gear request, one measured actual gear change, the confirmation hold and
    FOLLOW in the new gear with physical motion in the new direction. A
    segment-limited stage must stop at its scoped cusp without any request,
    gear change or FOLLOW of the next segment.
    Returns ``(checks, detail)``; nothing here trusts reported pass flags.
    """
    full = stage in FULL_STAGES
    directions = list(directions or [])
    n = len(directions)
    last = n - 1 if full else STAGES.index(stage) - 1
    cusps = report.get('cusps') or []
    segments = report.get('segments') or []
    expected_cusps = [
        {'from_segment': i, 'to_segment': i + 1,
         'from_direction': directions[i], 'to_direction': directions[i + 1]}
        for i in range(n - 1)
    ]
    keys = ('from_segment', 'to_segment', 'from_direction', 'to_direction')
    checks = {
        'path_cusps_consistent': bool(
            n and 0 <= last < n and (full or last < n - 1)
            and report.get('directions') == directions
            and all(isinstance(s, dict) for s in segments)
            and [(s.get('segment_id'), s.get('direction')) for s in segments]
            == list(enumerate(directions))
            and all(isinstance(c, dict) for c in cusps)
            and [{k: c.get(k) for k in keys} for c in cusps] == expected_cusps
        ),
    }
    mode = report.get('parking_controller_mode')
    checks['stage_scope'] = (
        mode == 'nmpc_parking_shadow' if stage == 'shadow'
        else mode == 'nmpc_parking_active' and report.get('active_through_segment') == last
    )
    detail = {'segment_count': n,
              'last_segment': last if checks['path_cusps_consistent'] else None,
              'expected_cusp_segments': [], 'expected_transitions': [],
              'horizons': {}, 'transitions': []}
    names = ('frame_integrity', 'cusp_horizons', 'cusp_transitions')
    if not full:
        names += ('no_next_segment_motion',)
    if not checks['path_cusps_consistent']:
        checks.update(dict.fromkeys(names, False))
        return checks, detail
    try:
        tel = _typed_telemetry(telemetry)
        ctl = _typed_control(rows)
    except (KeyError, TypeError, ValueError) as error:
        detail['error'] = 'Malformed telemetry/control evidence: ' + str(error)
        checks.update(dict.fromkeys(names, False))
        return checks, detail
    checks['frame_integrity'] = bool(tel and ctl) and all((
        _increasing([_number(r.get('frame')) for r in telemetry]),
        _increasing([r['time_s'] for r in tel]),
        _increasing([r['sim_time'] for r in ctl]),
        all(b['segment'] >= a['segment'] for a, b in zip(tel, tel[1:])),
        all(b['segment_id'] >= a['segment_id'] for a, b in zip(ctl, ctl[1:])),
        all(_finite(r[k]) for r in tel for k in ('x', 'y', 'yaw', 'speed_mps')),
    ))
    from project_support.parking_control import motion_evidence

    motion = motion_evidence(tel)
    stop_time = _number(report.get('stage_stop_sim_time'))
    cusp_ids = [s for s in range(last + 1) if s < n - 1]
    detail['expected_cusp_segments'] = cusp_ids
    for sid in cusp_ids:
        upper = stop_time if (not full and sid == last) else math.inf
        detail['horizons'][sid] = _horizon(ctl, sid, directions[sid],
                                           upper if upper is not None else -math.inf)
    checks['cusp_horizons'] = len(detail['horizons']) == len(cusp_ids) and all(
        h['pass'] for h in detail['horizons'].values())
    requests = report.get('gear_requests') or []
    initial = [g for g in requests if g.get('segment') == 0]
    transitions = [(s, directions[s - 1], directions[s]) for s in range(1, last + 1)]
    if len(initial) == 1 and initial[0].get('from_gear') != directions[0]:
        transitions.insert(0, (0, initial[0].get('from_gear'), directions[0]))
    detail['expected_transitions'] = [list(t) for t in transitions]
    actual = motion['actual_gear_transitions']
    detail['transitions'] = [_transition(s, a, b, report, tel, ctl, actual, motion)
                             for s, a, b in transitions]
    confirmations = report.get('GEAR_CHANGES') or []
    times = [(d.get('request_time_s'), d.get('confirmation_time_s'))
             for d in detail['transitions']]
    checks['cusp_transitions'] = bool(
        len(initial) == 1 and initial[0].get('to_gear') == directions[0]
        and _number(initial[0].get('speed_mps')) is not None
        and _number(initial[0].get('speed_mps')) < STOP_SPEED_MPS
        and len(requests) == last + 1
        and all(isinstance(g.get('segment'), int) and 0 <= g['segment'] <= last for g in requests)
        and len(confirmations) == len(transitions) == len(actual)
        and all(d['pass'] for d in detail['transitions'])
        and all(a[1] < b[0] for a, b in zip(times, times[1:]))
    )
    if not full:
        checks['no_next_segment_motion'] = bool(
            not any(g.get('segment', -1) > last for g in requests)
            and not any(c.get('segment', -1) > last for c in confirmations)
            and not any(r['segment_id'] > last for r in ctl)
            and not any(r['segment'] > last and r['phase'] == 'FOLLOW' for r in tel)
            and not any(k > last for k in motion['segment_motion_distance_m'])
            and tel[-1]['segment'] == last + 1 and tel[-1]['phase'] == 'SHIFT'
            and tel[-1]['actual_gear'] == directions[last]
            and tel[-1]['speed_mps'] < STOP_SPEED_MPS
            and _finite(stop_time) and abs(tel[-1]['time_s'] - stop_time) <= TIME_EPS
        )
    detail['measured_motion'] = {k: motion[k] for k in (
        'forward_distance_m', 'reverse_distance_m', 'segment_motion_distance_m')}
    return checks, detail


_REQUIRED = ('nmpc_summary.yaml', 'parking_control.csv', 'telemetry.csv',
             'parking_predictions.jsonl', 'path.yaml', 'nmpc_source_sha256.json')


def analyze(root, folder, stage, *, replay=False):
    """
    Analyze one parking evidence directory (read only).

    ``replay=False`` (live): sources must equal the current parking scope and
    the result carries the versioned ``source_identity``. ``replay=True``:
    the stored snapshot is strictly checked against its own recorded hashes
    (legacy receipts allowed, nothing executed from the evidence); the
    historical PASS/FAILED is returned with ``evidence_kind`` historical_replay
    and no ``source_identity``, so it can never be admitted as live proof.
    """
    if stage not in STAGES:
        raise ValueError('Unknown parking stage: ' + repr(stage))
    folder = Path(folder)
    kind = 'historical_replay' if replay else 'live'

    def failed(error, checks, **extra):
        return {'stage': stage, 'status': 'FAILED', 'evidence_kind': kind,
                'evidence': str(folder), 'error': error, **extra, 'checks': checks}

    try:
        report = yaml.safe_load((folder / 'result.yaml').read_text())
    except (OSError, yaml.YAMLError) as error:
        return failed('Missing evidence input: result.yaml: ' + str(error),
                      {'inputs_present': False})
    if not isinstance(report, dict):
        return failed('Malformed evidence input: result.yaml', {'inputs_present': False})
    if not (folder / 'nmpc_summary.yaml').exists():
        return failed(report.get('error', 'Parking stopped before NMPC initialization'),
                      {'nmpc_initialized': False},
                      cleanup_errors=report.get('cleanup_errors', []))
    required = _REQUIRED + (() if stage == 'shadow' else ('parking_publications.csv',))
    missing = [n for n in required if not (folder / n).is_file()]
    missing += [] if (folder / 'nmpc_source').is_dir() else ['nmpc_source/']
    if missing:
        return failed('Missing evidence input: ' + ', '.join(missing), {'inputs_present': False})
    try:
        return _analyze(root, folder, stage, replay, kind, report)
    except (KeyError, TypeError, ValueError, IndexError, ZeroDivisionError, csv.Error,
            yaml.YAMLError, OSError) as error:
        return failed('Malformed evidence input: ' + type(error).__name__ + ': ' + str(error),
                      {'inputs_present': False})


def _analyze(root, folder, stage, replay, kind, report):
    summary = yaml.safe_load((folder / 'nmpc_summary.yaml').read_text())
    with (folder / 'parking_control.csv').open() as stream:
        rows = list(csv.DictReader(stream))
    with (folder / 'telemetry.csv').open() as stream:
        telemetry = list(csv.DictReader(stream))
    predictions = [
        json.loads(line)
        for line in (folder / 'parking_predictions.jsonl').read_text().splitlines()
    ]
    receipt = json.loads((folder / 'nmpc_source_sha256.json').read_text())
    # Live: every recorded file must be present. Replay may read a data-only
    # archive whose Python was stripped; absent .py files are listed, all
    # present files and every non-Python input must still match exactly.
    snapshot = verify_snapshot(folder / 'nmpc_source', receipt, allow_absent_python=replay)
    problems = snapshot['problems']
    source = {'receipt_sha256': receipt_digest(receipt),
              'receipt_files': len(receipt) if isinstance(receipt, dict) else 0,
              'verified_files': snapshot['verified'],
              'absent_python': snapshot['absent_python'],
              'problems': problems}
    if replay:
        source_checks = {'historical_source_receipt': not problems}
    else:
        try:
            current = source_manifest(root, 'parking')
        except RuntimeError as error:
            current = None
            problems.append(str(error))
        source_checks = {'current_source': not problems and receipt == current}
    try:
        directions = path_directions(yaml.safe_load((folder / 'path.yaml').read_text())['path'])
    except (KeyError, TypeError, ValueError) as error:
        directions = []
        source['path_error'] = str(error)
    cusp_checks, cusp_detail = cusp_evidence(report, rows, telemetry, directions, stage)
    last = cusp_detail['last_segment']
    expected = list(range(last + 1)) if last is not None else None
    motion = [r for r in rows if r['phase'] == 'FOLLOW']
    segments = sorted({int(r['segment_id']) for r in motion})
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
        **source_checks,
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
        **cusp_checks,
        'lease_fault_zero': not report.get('parking_lease_fault'),
        'clearance': report.get('minimum_clearance_m', 0) > 0.50,
    }
    if stage in FULL_STAGES:
        checks.update(
            parked=report.get('PARKING_DRIVE') == 'SUCCESS' and report.get('state') == 'PARKED',
            reverse_steering=reverse_ok,
            final_position=report.get('PARKING_FINAL_POSITION_ERROR', math.inf) <= 0.25,
            final_yaw=report.get('PARKING_FINAL_YAW_ERROR', math.inf) <= 1.0,
            final_speed=report.get('final_speed_mps', math.inf) <= 0.05,
            final_hold=report.get('stable_goal_hold_s', 0) >= 1.0,
        )
    else:
        checks['stage_stop'] = (
            report.get('PARKING_STAGE') == 'STOPPED_AT_CUSP'
            and report.get('stage_stop_speed', 1) < STOP_SPEED_MPS
            and last is not None
            and report.get('stage_stop_segment') == last
        )
        if last is None or last > 0:
            checks['reverse_steering'] = reverse_ok
    changes = report.get('GEAR_CHANGES', [])
    checks['gear_safety'] = all(
        e['speed_mps'] < STOP_SPEED_MPS and e['confirmed_hold_s'] >= CONFIRM_HOLD_S
        for e in changes
    )
    if stage != 'shadow':
        with (folder / 'parking_publications.csv').open() as stream:
            pub = list(csv.DictReader(stream))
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
    result = {
        'stage': stage,
        'status': 'PASS' if all(checks.values()) else 'FAILED',
        'evidence_kind': kind,
    }
    if not replay:
        result['source_identity'] = (
            identity_from_manifest('parking', receipt)
            if isinstance(receipt, dict) and receipt else None)
    result.update({
        'source_receipt': source,
        'evidence': str(folder),
        'checks': checks,
        'solver': summary,
        'segment_metrics': metrics,
        'cusp_horizons': cusp_detail['horizons'],
        'cusp_transitions': cusp_detail['transitions'],
        'cusp_scope': {k: cusp_detail.get(k) for k in (
            'segment_count', 'last_segment', 'expected_cusp_segments', 'expected_transitions',
            'measured_motion', 'error')},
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
    })
    return result
