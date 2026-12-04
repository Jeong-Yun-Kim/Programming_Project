"""Evidence-based stage admission and parking NMPC acceptance/metrics."""

from bisect import bisect_left, bisect_right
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
# Validated reverse_candidate_0136 maneuver: forward/reverse/forward/reverse,
# three cusps. Fixed independently so a shortened path+report pair fails.
REFERENCE_DIRECTIONS = (1, -1, 1, -1)
POSE_EPS = 1e-6
# Measured actor origin at the cusp event (supervisor switches at <0.17 m;
# largest accepted observation 0.17 m).
CUSP_REACH_M = 0.3
# Logged distance_to_cusp is the runtime's remaining arc length on the active
# segment polyline (ReferenceTrajectory.project), not the straight-line
# distance, which differs by up to 0.106 m at 0.15 m accepted lateral error.
# Recomputing it from path.yaml reproduced all 1387 archived near samples to
# 4e-14 m; the logged actor pose equals the telemetry pose of the same tick.
NEAR_TAIL_M = 1.0
DISTANCE_AGREEMENT_M = 1e-3
PARKING_CORRIDOR_M = 0.6  # ParkingNMPC projection max_distance
WEIGHT_MODES = ('fixed', 'adaptive')
__all__ = ['STAGES', 'analyze', 'cusp_evidence', 'error_metrics', 'require_prerequisite',
           'source_identity', 'weight_request']


def weight_request(environ):
    """
    Return the requested ``(weight_mode, adaptive_shadow)`` of a parking NMPC run.

    Reads the variables ParkingRuntime uses, with its defaults (fixed actual
    weights, no shadow). Any other value is rejected rather than silently
    reinterpreted, before CARLA is imported or prepared.
    """
    mode = environ.get('NMPC_WEIGHT_MODE', 'fixed')
    shadow = environ.get('NMPC_ADAPTIVE_SHADOW', '0')
    if mode not in WEIGHT_MODES or shadow not in ('0', '1'):
        raise ValueError(
            f'Invalid NMPC_WEIGHT_MODE={mode!r} / NMPC_ADAPTIVE_SHADOW={shadow!r}')
    if shadow == '1' and mode != 'fixed':
        raise ValueError('NMPC_ADAPTIVE_SHADOW=1 requires fixed actual weights')
    return mode, shadow == '1'


def require_prerequisite(root, through, path, *, full_mission=False):
    """
    Admit only a live PASS of the expected stage from the current parking source.

    A live ``active_full`` PASS of the same source intentionally supersedes
    every segment-limited stage (it executed all of their segments). Parking
    admission is proven with fixed actual weights only: the proof's measured
    ``weight_mode`` must be fixed and its ``adaptive_shadow`` a boolean.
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
        or proof.get('weight_mode') != 'fixed'
        or not isinstance(proof.get('adaptive_shadow'), bool)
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


def path_segments(path):
    """Split the executed Hybrid A* path exactly as the parking supervisor does."""
    from project_support.hybrid_astar_parking import split_directions

    return split_directions(path)


def path_directions(path):
    """Motion-segment directions of the executed Hybrid A* path."""
    return [int(segment[-1][3]) for segment in path_segments(path)]


def _stopped(value):
    """Measured stop speed: finite, nonnegative and below the supervisor threshold."""
    return _finite(value) and 0 <= value < STOP_SPEED_MPS


def _unit(value):
    return _finite(value) and 0 <= value <= 1


def _pose(value):
    try:
        pose = [float(v) for v in value[:3]]
    except (TypeError, ValueError):
        return None
    return pose if len(pose) == 3 and all(math.isfinite(v) for v in pose) else None


def _same_pose(a, b):
    return a is not None and b is not None and all(abs(x - y) <= POSE_EPS for x, y in zip(a, b))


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
            'x': float(r['x']),
            'y': float(r['y']),
            'distance_to_cusp': _number(r['distance_to_cusp']) if r['distance_to_cusp'] else None,
            'terminal_v_ref': _number(r['terminal_v_ref']),
            'predicted_terminal_v': _number(r['predicted_terminal_v']),
        }
        for r in rows
    ]


def _remaining_on_tail(segment, x, y):
    """Remaining arc length to the segment end and cross-track error of ``(x, y)``."""
    from project_support.traffic_signal_mapping import project

    points = [{'x': p[0], 'y': p[1]} for p in segment]
    s = [0.0]
    for a, b in zip(points, points[1:]):
        s.append(s[-1] + math.hypot(b['x'] - a['x'], b['y'] - a['y']))
    first = max(0, bisect_left(s, s[-1] - NEAR_TAIL_M) - 1)
    try:
        hit = project({'x': x, 'y': y}, points[first:])
    except ValueError:
        return math.nan, math.nan
    return s[-1] - s[first] - hit['s_m'], hit['error_m']


def _telemetry_at(tel, times, t):
    lo, hi = bisect_left(times, t - TIME_EPS), bisect_right(times, t + TIME_EPS)
    return tel[lo:hi] if _finite(t) else []


def _horizon(ctl, sid, direction, upper, segment, tel):
    """Near-cusp NMPC samples of one cusp-ending segment, bound to measured geometry."""
    seg = [r for r in ctl if r['segment_id'] == sid]
    follow = [r['sim_time'] for r in seg if r['phase'] == 'FOLLOW']
    near = [
        r for r in seg
        if _finite(r['distance_to_cusp']) and 0 <= r['distance_to_cusp'] < CUSP_WINDOW_M
    ]
    times = [r['sim_time'] for r in near]
    finite = bool(seg) and all(
        _finite(r['distance_to_cusp']) and r['distance_to_cusp'] >= 0
        and _finite(r['terminal_v_ref']) and _finite(r['predicted_terminal_v'])
        for r in seg
    )
    # Bind each near sample to the measured actor pose of the same tick and
    # recompute its remaining distance on the executed path.yaml segment, so
    # editing only near-cusp log values cannot manufacture an approach.
    tel_times = [r['time_s'] for r in tel]
    measured = [_telemetry_at(tel, tel_times, r['sim_time']) for r in near]
    bound = [len(m) == 1 and abs(m[0]['time_s'] - r['sim_time']) <= TIME_EPS
             and abs(m[0]['x'] - r['x']) <= POSE_EPS and abs(m[0]['y'] - r['y']) <= POSE_EPS
             for r, m in zip(near, measured)]
    geometry = [_remaining_on_tail(segment, r['x'], r['y']) for r in near]
    gaps = [abs(g[0] - r['distance_to_cusp']) for g, r in zip(geometry, near)]
    tracks = [g[1] for g in geometry]
    h = {
        'samples': len(near),
        'follow_samples': sum(r['phase'] == 'FOLLOW' for r in near),
        'direction': bool(near) and all(r['direction'] == direction for r in near),
        'finite': finite,
        'telemetry_bound': bool(bound) and all(bound),
        'position_consistent': bool(gaps) and all(_finite(g) for g in gaps + tracks)
        and max(gaps) <= DISTANCE_AGREEMENT_M and max(tracks) <= PARKING_CORRIDOR_M,
        'max_distance_gap_m': max(gaps) if gaps and all(_finite(g) for g in gaps) else None,
        'max_cross_track_m': max(tracks) if tracks and all(_finite(g) for g in tracks)
        else None,
        'time': bool(near) and bool(follow) and _increasing(times)
        and times[0] >= follow[0] and times[-1] <= upper + TIME_EPS,
        'terminal_reference_zero': bool(near) and finite
        and all(r['terminal_v_ref'] == 0 for r in near),
        'min_predicted_terminal_speed': min(abs(r['predicted_terminal_v']) for r in near)
        if near and finite else None,
    }
    h['pass'] = bool(
        h['samples'] and h['follow_samples'] and h['direction'] and h['finite']
        and h['telemetry_bound'] and h['position_consistent'] and h['time']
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
        and _stopped(_number(request.get('speed_mps')))
    )
    window = [r for r in tel
              if t_request - STOP_HOLD_S + 1e-3 <= r['time_s'] <= t_request + TIME_EPS]
    d['stop_samples'] = len(window)
    d['stopped_before_request'] = len(window) >= 3 and all(
        _stopped(r['speed_mps']) and r['brake'] >= 0.99 and r['throttle'] == 0
        and r['actual_gear'] == before and r['segment'] == segment
        and r['phase'] in ('BRAKE', 'SHIFT')
        for r in window
    ) and abs(window[-1]['time_s'] - t_request) <= TIME_EPS
    previous = [r['time_s'] for r in tel if r['segment'] == segment - 1 and r['phase'] == 'FOLLOW']
    shifted = [
        a for a in actual
        if a['from_gear'] == before and a['to_gear'] == after
        and t_request - TIME_EPS <= a['time_s'] <= t_confirm + TIME_EPS
    ]
    d['actual_gear_change'] = len(shifted) == 1 and (
        _stopped(shifted[0]['speed_mps']) and _stopped(shifted[0]['previous_speed_mps'])
        and _finite(shifted[0]['previous_brake']) and shifted[0]['previous_brake'] >= 0.99
    )
    t_actual = shifted[0]['time_s'] if len(shifted) == 1 else math.nan
    d['actual_time_s'] = t_actual
    hold = _number(confirmation.get('confirmed_hold_s'))
    d['confirmation'] = bool(
        confirmation.get('from_gear') == before and confirmation.get('to_gear') == after
        and _finite(_number(confirmation.get('request_time_s')))
        and abs(_number(confirmation.get('request_time_s')) - t_request) <= TIME_EPS
        and _finite(hold) and hold >= CONFIRM_HOLD_S - TIME_EPS
        and _stopped(_number(confirmation.get('speed_mps')))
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
        and _finite(d['motion_distance_m']) and d['motion_distance_m'] > SEGMENT_MOTION_M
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


_CUSP_KEYS = ('from_segment', 'to_segment', 'from_direction', 'to_direction')


def _cusp_meta(cusps):
    if not isinstance(cusps, list) or not all(isinstance(c, dict) for c in cusps):
        return None
    return [{k: c.get(k) for k in _CUSP_KEYS} for c in cusps]


def _segment_meta(segments):
    if not isinstance(segments, list) or not all(isinstance(s, dict) for s in segments):
        return None
    return [(s.get('segment_id'), s.get('direction')) for s in segments]


def cusp_evidence(report, rows, telemetry, path_document, stage):
    """
    Derive this stage's expected cusps from the executed path and prove each one.

    ``path_document`` is the run's ``path.yaml``. Its executed path, split as
    the supervisor does, must give the validated F/R/F/R maneuver
    (``REFERENCE_DIRECTIONS``); the directions, segments and cusp
    pose/from/to recorded in ``path.yaml`` and ``result.yaml`` must equal the
    split. Segments ``0..last`` are in the stage scope (``last`` is the final
    segment for shadow/active_full, else the stage's ``through`` segment).
    Every in-scope cusp needs finite, nonnegative, same-direction, time-ordered
    near-cusp NMPC samples whose logged pose equals the same-tick telemetry
    pose and whose logged distance equals the remaining arc length recomputed
    on the executed segment, a zero terminal reference, a near-zero predicted
    terminal speed and a measured telemetry pose at the cusp event (gear
    request or stage stop). Every in-scope direction change needs, in order, a
    brake-held standstill, one gear request, one measured actual gear change,
    the confirmation hold and FOLLOW in the new gear with physical motion in
    the new direction. A segment-limited stage must stop at its scoped cusp
    without any request, gear change or FOLLOW of the next segment.
    Returns ``(checks, detail)``; nothing here trusts reported pass flags.
    """
    full = stage in FULL_STAGES
    document = path_document if isinstance(path_document, dict) else {}
    try:
        executed = path_segments(document['path'])
    except (KeyError, TypeError, ValueError):
        executed = []
    directions = [int(segment[-1][3]) for segment in executed]
    ends = [_pose(segment[-1]) for segment in executed]
    n = len(directions)
    last = n - 1 if full else STAGES.index(stage) - 1
    expected_cusps = [
        {'from_segment': i, 'to_segment': i + 1,
         'from_direction': directions[i], 'to_direction': directions[i + 1]}
        for i in range(n - 1)
    ]
    recorded = [c for source in (report.get('cusps'), document.get('cusps'))
                if isinstance(source, list) for c in source]
    checks = {
        'path_cusps_consistent': bool(
            directions == list(REFERENCE_DIRECTIONS)
            and 0 <= last < n and (full or last < n - 1)
            and report.get('directions') == directions == document.get('directions')
            and _segment_meta(report.get('segments')) == list(enumerate(directions))
            and _segment_meta(document.get('segments')) == list(enumerate(directions))
            and _cusp_meta(report.get('cusps')) == expected_cusps
            and _cusp_meta(document.get('cusps')) == expected_cusps
            and all(_same_pose(_pose(c.get('pose')), ends[c['from_segment']])
                    for c in recorded)
        ),
    }
    mode = report.get('parking_controller_mode')
    checks['stage_scope'] = (
        mode == 'nmpc_parking_shadow' if stage == 'shadow'
        else mode == 'nmpc_parking_active' and report.get('active_through_segment') == last
    )
    detail = {'segment_count': n, 'directions': directions,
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
        all(_finite(r[k]) for r in tel for k in ('x', 'y', 'yaw', 'signed_speed_mps')),
        all(_finite(r['speed_mps']) and r['speed_mps'] >= 0 for r in tel),
        all(_unit(r['brake']) and _unit(r['throttle']) for r in tel),
        all(_finite(r['x']) and _finite(r['y']) for r in ctl),
    ))
    from project_support.parking_control import motion_evidence

    motion = motion_evidence(tel)
    stop_time = _number(report.get('stage_stop_sim_time'))
    cusp_ids = [s for s in range(last + 1) if s < n - 1]
    detail['expected_cusp_segments'] = cusp_ids
    for sid in cusp_ids:
        upper = stop_time if (not full and sid == last) else math.inf
        detail['horizons'][sid] = _horizon(ctl, sid, directions[sid],
                                           upper if upper is not None else -math.inf,
                                           executed[sid], tel)
    requests = report.get('gear_requests') or []
    initial = [g for g in requests if g.get('segment') == 0]
    transitions = [(s, directions[s - 1], directions[s]) for s in range(1, last + 1)]
    if len(initial) == 1 and initial[0].get('from_gear') != directions[0]:
        transitions.insert(0, (0, initial[0].get('from_gear'), directions[0]))
    detail['expected_transitions'] = [list(t) for t in transitions]
    actual = motion['actual_gear_transitions']
    detail['transitions'] = [_transition(s, a, b, report, tel, ctl, actual, motion)
                             for s, a, b in transitions]
    # The measured actor must physically be at each cusp when the supervisor
    # requests the next gear (or, for the scoped final cusp, stops the stage).
    events = {d['segment'] - 1: d.get('request_time_s') for d in detail['transitions']}
    if not full:
        events[last] = stop_time
    for sid, h in detail['horizons'].items():
        at = [r for r in tel if _finite(events.get(sid))
              and abs(r['time_s'] - events[sid]) <= TIME_EPS]
        h['approach_distance_m'] = (math.hypot(at[0]['x'] - ends[sid][0],
                                               at[0]['y'] - ends[sid][1])
                                    if len(at) == 1 else None)
        h['reached'] = _finite(h['approach_distance_m']) and \
            h['approach_distance_m'] <= CUSP_REACH_M
        h['pass'] = h['pass'] and h['reached']
    checks['cusp_horizons'] = len(detail['horizons']) == len(cusp_ids) and all(
        h['pass'] for h in detail['horizons'].values())
    confirmations = report.get('GEAR_CHANGES') or []
    times = [(d.get('request_time_s'), d.get('confirmation_time_s'))
             for d in detail['transitions']]
    checks['cusp_transitions'] = bool(
        len(initial) == 1 and initial[0].get('to_gear') == directions[0]
        and _stopped(_number(initial[0].get('speed_mps')))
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
            and _stopped(tel[-1]['speed_mps'])
            and _finite(stop_time) and abs(tel[-1]['time_s'] - stop_time) <= TIME_EPS
        )
    detail['measured_motion'] = {k: motion[k] for k in (
        'forward_distance_m', 'reverse_distance_m', 'segment_motion_distance_m')}
    return checks, detail


def weight_evidence(folder, rows, report, replay, *, context_logged):
    """
    Bind the actual/shadow weight mode to the measured per-solve context log.

    ``context.csv`` (ContextRuntime) must have exactly one row per logged
    solve (same sim_time, segment and phase) and one consistent mode; fixed
    actual weights also mean zero actual goal-precision beta. The run's
    requested mode (result.yaml) must equal the measured one. Only the
    integrated road-to-parking ``handoff`` may drive adaptive weights; every
    other run, including all standalone admission stages, must be fixed.
    ``context_logged`` tells whether the run's own source receipt records the
    context logger (``.../context_runtime.py``). Only a replay of a legacy
    version without it may report the mode as unrecorded (no check); a run
    whose version logged context.csv fails when the file is absent.
    """
    requested = (report.get('weight_mode'), report.get('adaptive_shadow'))
    detail = {'weight_mode': None, 'adaptive_shadow': None, 'context_rows': 0,
              'requested_weight_mode': requested[0],
              'requested_adaptive_shadow': requested[1], 'run_mode': report.get('mode'),
              'context_logger_in_receipt': context_logged}
    path = folder / 'context.csv'
    if not path.is_file():
        if replay and not context_logged and requested == (None, None):
            detail['note'] = '미기록 (unrecorded): legacy run before context.csv logging'
            return {}, detail
        return {'weight_mode_measured': False}, detail
    with path.open() as stream:
        context = list(csv.DictReader(stream))
    detail['context_rows'] = len(context)
    bound = bool(context) and len(context) == len(rows) and all(
        _number(c.get('sim_time')) == _number(r['sim_time'])
        and c.get('segment_id') == r['segment_id'] and c.get('phase') == r['phase']
        for c, r in zip(context, rows)
    )
    modes = {c.get('weight_mode') for c in context}
    shadows = {c.get('adaptive_shadow') for c in context}
    mode = next(iter(modes)) if len(modes) == 1 else None
    shadow = {'True': True, 'False': False}.get(next(iter(shadows))) \
        if len(shadows) == 1 else None
    consistent = (mode in WEIGHT_MODES and shadow is not None
                  and not (shadow and mode != 'fixed'))
    fixed_actual = mode == 'fixed' and all(_number(c.get('actual_beta')) == 0 for c in context)
    if consistent:
        detail.update(weight_mode=mode, adaptive_shadow=shadow)
    checks = {'weight_mode_measured': bool(
        bound and consistent and (mode == 'adaptive' or fixed_actual)
        and (requested == (mode, shadow) or (replay and requested == (None, None))))}
    if report.get('mode') != 'handoff':
        checks['standalone_fixed_weights'] = bool(consistent and fixed_actual)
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
    required = (_REQUIRED + (() if stage == 'shadow' else ('parking_publications.csv',))
                + (() if replay else ('context.csv',)))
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
    recorded_python = [k for k in receipt if str(k).endswith('.py')] \
        if isinstance(receipt, dict) else []
    absent = snapshot['absent_python']
    source = {'receipt_sha256': receipt_digest(receipt),
              'receipt_files': len(receipt) if isinstance(receipt, dict) else 0,
              'verified_files': snapshot['verified'],
              'python_snapshot': 'VERIFIED' if not absent
              else 'NOT_PROVIDED_UNVERIFIABLE' if len(absent) == len(recorded_python)
              else 'PARTIALLY_NOT_PROVIDED_UNVERIFIABLE',
              'absent_python': absent,
              'problems': problems}
    if absent:
        source['python_snapshot_note'] = (
            '미제공/확인 불가 (not provided / unverifiable): recorded executable .py '
            'snapshot files are absent from this data-only archive and were never executed; '
            'all present files and every non-Python input matched their recorded hashes.')
    if replay:
        source_checks = {'historical_source_receipt': not problems}
    else:
        try:
            current = source_manifest(root, 'parking')
        except RuntimeError as error:
            current = None
            problems.append(str(error))
        source_checks = {'current_source': not problems and receipt == current}
    path_document = yaml.safe_load((folder / 'path.yaml').read_text())
    cusp_checks, cusp_detail = cusp_evidence(report, rows, telemetry, path_document, stage)
    # The run's receipt says whether its version had the context logger.
    context_logged = isinstance(receipt, dict) and any(
        str(label).endswith('/context_runtime.py') for label in receipt)
    weight_checks, weights = weight_evidence(folder, rows, report, replay,
                                             context_logged=context_logged)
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
        **weight_checks,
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
        # Measured from context.csv (None when unrecorded or inconsistent).
        'weight_mode': weights['weight_mode'],
        'adaptive_shadow': weights['adaptive_shadow'],
    }
    if not replay:
        result['source_identity'] = (
            identity_from_manifest('parking', receipt)
            if isinstance(receipt, dict) and receipt else None)
    result.update({
        'source_receipt': source,
        'weight_evidence': weights,
        'evidence': str(folder),
        'checks': checks,
        'solver': summary,
        'segment_metrics': metrics,
        'cusp_horizons': cusp_detail['horizons'],
        'cusp_transitions': cusp_detail['transitions'],
        'cusp_scope': {k: cusp_detail.get(k) for k in (
            'segment_count', 'directions', 'last_segment', 'expected_cusp_segments',
            'expected_transitions', 'measured_motion', 'error')},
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
