"""Stage-scoped cusp evidence: derived expectations, named failures, real accepted runs."""

import copy
import csv
import hashlib
import json
import os
from pathlib import Path
import shutil
import sys

import pytest
import yaml

ROOT = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(ROOT / 'scripts'), str(ROOT / 'ros2_ws/src/project_support')]
from nmpc_parking_validation import (  # noqa: E402,I100
    analyze,
    cusp_evidence,
    path_directions,
    STAGES,
)

DIRECTIONS = [1, -1, 1, -1]
DT = 0.05
T0 = 100.0
LENGTH = 1.5
SPEED = 0.5


def end_x(direction):
    return LENGTH if direction > 0 else 0.0


def path_document(directions):
    """path.yaml for straight F/R alternation along x, ROS map actor-origin poses."""
    points = []
    for i, d in enumerate(directions):
        for k in range(0 if i == 0 else 1, 16):
            points.append([round(k * 0.1 if d > 0 else LENGTH - k * 0.1, 10), 0.0, 0.0, d])
    cusps = [{'pose': [end_x(directions[i]), 0.0, 0.0], 'from_segment': i, 'to_segment': i + 1,
              'from_direction': directions[i], 'to_direction': directions[i + 1]}
             for i in range(len(directions) - 1)]
    return {'coordinates': 'ROS map', 'path': points,
            'reference_point': 'CARLA actor origin in ROS map',
            'segments': [{'segment_id': i, 'direction': d} for i, d in enumerate(directions)],
            'directions': list(directions), 'cusps': cusps}


def simulate(stage, directions=DIRECTIONS):
    """Simulate the supervisor: BRAKE .3 s, SHIFT request, actual gear, .2 s hold, FOLLOW."""
    full = stage in ('shadow', 'active_full')
    n = len(directions)
    last = n - 1 if full else STAGES.index(stage) - 1
    tel, ctl, requests, changes = [], [], [], []
    st = {'k': 0, 'x': 0.0, 'nmpc': 0, 'prev': None}

    def tick(phase, v, gear, requested, seg):
        t = T0 + st['k'] * DT
        st['k'] += 1
        released = phase == 'FOLLOW' and st['prev'] == ('FOLLOW', seg)
        if released:
            st['nmpc'] = seg
        st['x'] += v * DT
        tel.append({'frame': 1000 + st['k'], 'time_s': t, 'x': st['x'], 'y': 0.0, 'yaw': 0.0,
                    'speed_mps': abs(v), 'actual_gear': gear, 'signed_speed_mps': v,
                    'segment': seg, 'phase': phase, 'target_signed_speed_mps': v,
                    'throttle': 0.2 if phase == 'FOLLOW' else 0.0,
                    'brake': 0.0 if phase == 'FOLLOW' else 1.0, 'steer': 0.0,
                    'requested_gear': requested})
        nm = st['nmpc']
        remaining = abs(end_x(directions[nm]) - st['x'])
        ctl.append({'sim_time': t, 'phase': 'FOLLOW' if released else 'SUPERVISOR_HOLD',
                    'segment_id': nm, 'direction': directions[nm], 'gear': gear,
                    'x': st['x'], 'y': 0.0,
                    'distance_to_cusp': remaining if nm < n - 1 else '',
                    'terminal_v_ref': 0.0 if remaining < 1.0 else 0.5,
                    'predicted_terminal_v': 0.0 if remaining < 1.0 else 0.4})
        st['prev'] = (phase, seg)
        return t

    def follow(seg):
        while abs(end_x(directions[seg]) - st['x']) >= 0.15:
            tick('FOLLOW', SPEED * directions[seg], directions[seg], directions[seg], seg)

    d0 = directions[0]
    for _ in range(6):
        tick('BRAKE', 0.0, d0, d0, 0)
    tick('SHIFT', 0.0, d0, d0, 0)
    t_request = tick('SHIFT', 0.0, d0, d0, 0)
    requests.append({'time_s': t_request, 'from_gear': d0, 'to_gear': d0, 'speed_mps': 0.0,
                     'segment': 0})
    for _ in range(3):
        tick('SHIFT', 0.0, d0, d0, 0)
    tick('FOLLOW', 0.0, d0, d0, 0)
    follow(0)
    stop_time = None
    for seg in range(1, n):
        before, after = directions[seg - 1], directions[seg]
        tick('BRAKE', 0.3 * before, before, before, seg)
        for _ in range(6):
            tick('BRAKE', 0.0, before, before, seg)
        shift = tick('SHIFT', 0.0, before, before, seg)
        if seg > last:
            stop_time = shift
            break
        t_request = tick('SHIFT', 0.0, before, after, seg)
        requests.append({'time_s': t_request, 'from_gear': before, 'to_gear': after,
                         'speed_mps': 0.0, 'segment': seg})
        t_actual = tick('SHIFT', 0.0, after, after, seg)
        for _ in range(3):
            tick('SHIFT', 0.0, after, after, seg)
        t_confirm = tick('FOLLOW', 0.0, after, after, seg)
        changes.append({'time_s': t_confirm, 'from_gear': before, 'to_gear': after,
                        'speed_mps': 0.0, 'segment': seg, 'request_time_s': t_request,
                        'confirmed_hold_s': t_confirm - t_actual})
        follow(seg)
    if full:
        for _ in range(25):
            tick('PARKED_HOLD', 0.0, directions[-1], directions[-1], n - 1)
    path = path_document(directions)
    report = {
        'directions': list(directions),
        'segments': [{'segment_id': i, 'direction': d, 'length_m': LENGTH}
                     for i, d in enumerate(directions)],
        'cusps': [dict(c, pose=list(c['pose'])) for c in path['cusps']],
        'gear_requests': requests,
        'GEAR_CHANGES': changes,
        'parking_controller_mode': 'nmpc_parking_shadow' if stage == 'shadow'
        else 'nmpc_parking_active',
    }
    if stage != 'shadow':
        report['active_through_segment'] = last
    if not full:
        report.update(PARKING_STAGE='STOPPED_AT_CUSP', stage_stop_sim_time=stop_time,
                      stage_stop_speed=0.0, stage_stop_segment=last)

    def text(rows):
        return [{k: v if isinstance(v, str) else str(v) for k, v in r.items()} for r in rows]

    return report, text(ctl), text(tel), path


def evaluate(stage, mutate=None, path_mutate=None, directions=DIRECTIONS):
    report, rows, tel, path = simulate(stage, directions)
    if mutate:
        mutate(report, rows, tel)
    if path_mutate:
        path_mutate(path)
    return cusp_evidence(report, rows, tel, path, stage)


def near(rows, sid):
    return [r for r in rows if r['segment_id'] == str(sid) and r['distance_to_cusp']
            and float(r['distance_to_cusp']) < 0.3]


EXPECTED = {
    'shadow': ([0, 1, 2], [1, 2, 3]),
    'active_segment0': ([0], []),
    'active_segment01': ([0, 1], [1]),
    'active_segment012': ([0, 1, 2], [1, 2]),
    'active_full': ([0, 1, 2], [1, 2, 3]),
}


@pytest.mark.parametrize('stage', STAGES)
def test_expected_cusps_are_derived_from_path_and_stage_reached(stage):
    checks, detail = evaluate(stage)
    assert all(checks.values()), checks
    horizons, transitions = EXPECTED[stage]
    assert detail['expected_cusp_segments'] == horizons
    assert [t[0] for t in detail['expected_transitions']] == transitions
    assert sorted(detail['horizons']) == horizons
    assert all(h['follow_samples'] > 0 and h['min_predicted_terminal_speed'] == 0.0
               for h in detail['horizons'].values())
    assert ('no_next_segment_motion' in checks) == (stage not in ('shadow', 'active_full'))


def drop_near(sids, phases=('FOLLOW', 'SUPERVISOR_HOLD')):
    def mutate(report, rows, tel):
        doomed = {id(r) for sid in sids for r in near(rows, sid) if r['phase'] in phases}
        rows[:] = [r for r in rows if id(r) not in doomed]
    return mutate


def set_near(sid, index, **values):
    def mutate(report, rows, tel):
        targets = near(rows, sid)
        for r in (targets if index is None else [targets[index]]):
            r.update(values)
    return mutate


@pytest.mark.parametrize('stage,mutate', [
    ('active_full', drop_near([1])),                          # partial omission
    ('active_full', drop_near([0, 1, 2])),                    # full omission
    ('active_segment01', drop_near([1])),                     # scoped final cusp missing
    ('active_segment0', drop_near([0])),
    ('active_full', drop_near([0], phases=('FOLLOW',))),      # only supervisor-hold samples
    ('active_full', set_near(2, None, direction='-1')),       # wrong reference direction
    ('active_full', set_near(1, 0, predicted_terminal_v='nan')),  # NaN must not hide in min()
    ('active_full', set_near(1, 0, distance_to_cusp='inf')),
    ('active_full', set_near(1, 0, distance_to_cusp='-0.05')),  # negative remaining distance
    ('active_full', set_near(0, 0, terminal_v_ref='0.2')),    # nonzero terminal reference
    ('active_full', set_near(2, None, predicted_terminal_v='0.5')),
    ('active_segment012', set_near(2, -1, sim_time='99.0')),  # near sample before approach
], ids=['partial-missing', 'all-missing', 'scoped-final-missing', 'segment0-missing',
        'hold-only', 'direction', 'nan-terminal', 'inf-distance', 'negative-distance',
        'terminal-ref',
        'terminal-speed', 'time-window'])
def test_cusp_horizon_failures(stage, mutate):
    checks, _ = evaluate(stage, mutate)
    assert checks['cusp_horizons'] is False


def request_row(tel, report, segment):
    request = [g for g in report['gear_requests'] if g['segment'] == segment][0]['time_s']
    row, = [r for r in tel if abs(float(r['time_s']) - request) < 1e-9]
    return row


def forge_near_log(sid):
    """Rewrite only the near-cusp log values on rows far from the real cusp."""
    def mutate(report, rows, tel):
        drop_near([sid])(report, rows, tel)
        far = [r for r in rows if r['segment_id'] == str(sid) and r['phase'] == 'FOLLOW'][:6]
        for r in far:
            r.update(distance_to_cusp='0.1', terminal_v_ref='0.0', predicted_terminal_v='0.0')
    return mutate


def test_forged_near_log_is_bound_to_measured_position():
    checks, detail = evaluate('active_full', forge_near_log(1))
    h = detail['horizons'][1]
    assert h['samples'] > 0 and h['follow_samples'] > 0 and h['terminal_reference_zero']
    assert h['telemetry_bound'] and h['position_consistent'] is False
    assert h['max_distance_gap_m'] > 0.5
    assert checks['cusp_horizons'] is False


def forge_near_pose(report, rows, tel):
    """Move far control rows onto the cusp, but leave the measured telemetry."""
    drop_near([1])(report, rows, tel)
    for r in [r for r in rows if r['segment_id'] == '1' and r['phase'] == 'FOLLOW'][:6]:
        r.update(x='0.05', distance_to_cusp='0.05', terminal_v_ref='0.0',
                 predicted_terminal_v='0.0')


def lateral_offset(report, rows, tel):
    """Offset like accepted run 134131 (e_y 0.15 m, |euclid - arc| 0.106 m), which passes."""
    times = {r['sim_time'] for r in near(rows, 1)}
    for r in rows + tel:
        if r.get('sim_time', r.get('time_s')) in times:
            r['y'] = '0.15'


def test_forged_near_pose_must_match_same_tick_telemetry():
    checks, detail = evaluate('active_full', forge_near_pose)
    h = detail['horizons'][1]
    assert h['position_consistent'] and h['telemetry_bound'] is False
    assert checks['cusp_horizons'] is False


def test_lateral_offset_keeps_arc_length_consistency():
    checks, detail = evaluate('active_full', lateral_offset)
    h = detail['horizons'][1]
    assert h['max_cross_track_m'] == pytest.approx(0.15)
    assert h['max_distance_gap_m'] < 1e-9
    assert all(checks.values()), checks


def test_near_samples_outside_parking_corridor_fail():
    def mutate(report, rows, tel):
        times = {r['sim_time'] for r in near(rows, 2)}
        for r in rows + tel:
            if r.get('sim_time', r.get('time_s')) in times:
                r['y'] = '0.7'
    checks, detail = evaluate('active_full', mutate)
    assert detail['horizons'][2]['max_cross_track_m'] == pytest.approx(0.7)
    assert detail['horizons'][2]['position_consistent'] is False
    assert checks['cusp_horizons'] is False


@pytest.mark.parametrize('stage,sid,mutate', [
    ('active_full', 1, lambda r, rows, tel: request_row(tel, r, 2).update(x='0.9')),
    ('active_full', 2, lambda r, rows, tel: request_row(tel, r, 3).update(y='0.5')),
    ('active_segment01', 1, lambda r, rows, tel: tel[-1].update(x='0.6')),   # stage stop
], ids=['request-pose-far', 'request-pose-lateral', 'stage-stop-far'])
def test_actor_must_reach_the_cusp_pose(stage, sid, mutate):
    checks, detail = evaluate(stage, mutate)
    h = detail['horizons'][sid]
    assert h['position_consistent'] and h['reached'] is False
    assert h['approach_distance_m'] > 0.3
    assert checks['cusp_horizons'] is False


def swap_times(report, rows, tel):
    rows[10]['sim_time'], rows[11]['sim_time'] = rows[11]['sim_time'], rows[10]['sim_time']


@pytest.mark.parametrize('mutate', [
    lambda r, rows, tel: tel[20].update(frame=tel[19]['frame']),            # duplicate frame
    lambda r, rows, tel: tel[30].update(time_s=tel[29]['time_s']),          # stalled time
    swap_times,                                                            # reordered solves
    lambda r, rows, tel: rows[-1].update(segment_id='0'),                   # segment regression
    lambda r, rows, tel: tel[40].update(x='nan'),                           # non-finite pose
    lambda r, rows, tel: tel[41].update(signed_speed_mps='nan'),
    lambda r, rows, tel: tel[42].update(speed_mps='-0.01'),                 # negative speed
    lambda r, rows, tel: tel[43].update(brake='nan'),
    lambda r, rows, tel: tel[44].update(brake='1.5'),
    lambda r, rows, tel: tel[45].update(throttle='-0.1'),
    lambda r, rows, tel: rows[46].update(y='inf'),                          # control pose
], ids=['duplicate-frame', 'stalled-time', 'reordered-control', 'segment-regression', 'nan-pose',
        'nan-signed-speed', 'negative-speed', 'nan-brake', 'brake-range', 'throttle-range',
        'control-pose'])
def test_frame_anomalies_fail(mutate):
    checks, _ = evaluate('active_full', mutate)
    assert checks['frame_integrity'] is False


def window(tel, report, segment):
    request = [g for g in report['gear_requests'] if g['segment'] == segment][0]['time_s']
    return [r for r in tel if request - 0.25 <= float(r['time_s']) <= request + 1e-9]


def shift_rows(tel, segment):
    return [r for r in tel if r['segment'] == str(segment) and r['phase'] == 'SHIFT']


def follow_rows(tel, segment):
    return [r for r in tel if r['segment'] == str(segment) and r['phase'] == 'FOLLOW']


def no_actual_change(report, rows, tel):
    for r in shift_rows(tel, 1):
        r['actual_gear'] = '1'


def follow_before_confirmation(report, rows, tel):
    shift_rows(tel, 2)[-1]['phase'] = 'FOLLOW'


def no_motion(report, rows, tel):
    for r in follow_rows(tel, 2):
        r.update(x=follow_rows(tel, 2)[0]['x'], signed_speed_mps='0.0', speed_mps='0.0')


@pytest.mark.parametrize('mutate', [
    lambda r, rows, tel: r['gear_requests'].pop(2),                                 # missing
    lambda r, rows, tel: r['gear_requests'].append(dict(r['gear_requests'][2])),    # duplicate
    lambda r, rows, tel: r['gear_requests'][1].update(to_gear=1),                   # wrong gear
    lambda r, rows, tel: window(tel, r, 2)[0].update(speed_mps='0.2'),              # not stopped
    lambda r, rows, tel: window(tel, r, 3)[1].update(brake='0.5'),                  # not braked
    no_actual_change,                                                              # no feedback
    lambda r, rows, tel: follow_rows(tel, 3)[5].update(actual_gear='1'),            # extra change
    lambda r, rows, tel: r['GEAR_CHANGES'][0].update(confirmed_hold_s=0.1),         # short hold
    lambda r, rows, tel: r['GEAR_CHANGES'][1].update(request_time_s=0.0),           # unlinked
    lambda r, rows, tel: r['GEAR_CHANGES'].pop(),                                   # unconfirmed
    follow_before_confirmation,                                                    # early motion
    no_motion,                                                                     # no movement
    lambda r, rows, tel: [x.update(gear='1') for x in rows
                          if x['segment_id'] == '3' and x['phase'] == 'FOLLOW'][:1],
    lambda r, rows, tel: r['gear_requests'][2].update(speed_mps=float('-inf')),
    lambda r, rows, tel: r['gear_requests'][1].update(speed_mps=-0.01),
    lambda r, rows, tel: r['gear_requests'][3].update(speed_mps=float('nan')),
    lambda r, rows, tel: r['gear_requests'][0].update(speed_mps=-0.01),    # initial request
    lambda r, rows, tel: r['GEAR_CHANGES'][0].update(speed_mps=-0.01),
    lambda r, rows, tel: window(tel, r, 1)[2].update(speed_mps='-0.01'),
], ids=['request-missing', 'request-duplicate', 'request-gear', 'moving-request',
        'unbraked-request', 'no-actual-change', 'extra-actual-change', 'short-hold',
        'confirmation-unlinked', 'confirmation-missing', 'follow-before-confirmation',
        'no-motion', 'follow-gear-mismatch', 'request-speed-neg-inf', 'request-speed-negative',
        'request-speed-nan', 'initial-request-negative', 'confirmation-speed-negative',
        'window-speed-negative'])
def test_gear_transition_sequence_failures(mutate):
    checks, _ = evaluate('active_full', mutate)
    assert checks['cusp_transitions'] is False


def next_request(report, rows, tel):
    report['gear_requests'].append({'time_s': float(tel[-1]['time_s']), 'from_gear': -1,
                                    'to_gear': 1, 'speed_mps': 0.0, 'segment': 2})


def next_follow(report, rows, tel):
    tel.append(dict(tel[-1], frame=str(int(tel[-1]['frame']) + 1),
                    time_s=str(float(tel[-1]['time_s']) + DT), phase='FOLLOW'))


@pytest.mark.parametrize('mutate', [
    next_request,                                                         # next-segment request
    next_follow,                                                          # next-segment FOLLOW
    lambda r, rows, tel: tel[-1].update(phase='BRAKE'),                   # stop before SHIFT
    lambda r, rows, tel: r.update(stage_stop_sim_time=T0),                # stop record unlinked
], ids=['next-request', 'next-follow', 'not-shift', 'stop-time'])
def test_partial_stage_must_stop_at_its_cusp(mutate):
    checks, _ = evaluate('active_segment01', mutate)
    assert checks['no_next_segment_motion'] is False


def forge_pose(report, rows, tel):
    report['cusps'][1]['pose'][0] += 0.5


@pytest.mark.parametrize('mutate,path_mutate,directions', [
    (lambda r, rows, tel: r.update(directions=[1, -1, 1]), None, DIRECTIONS),
    (lambda r, rows, tel: r['cusps'].pop(), None, DIRECTIONS),
    (lambda r, rows, tel: r['cusps'][1].update(to_direction=-1), None, DIRECTIONS),
    (forge_pose, None, DIRECTIONS),                                    # forged result pose
    (None, lambda p: p['cusps'][2]['pose'].__setitem__(1, 0.4), DIRECTIONS),  # path.yaml pose
    (None, lambda p: p['cusps'][0].update(from_segment=1), DIRECTIONS),
    (None, lambda p: p.update(directions=[1, -1, 1]), DIRECTIONS),
    (None, lambda p: p['segments'].pop(), DIRECTIONS),
    (None, lambda p: p.update(path=p['path'][:40]), DIRECTIONS),     # executed path shortened
    (None, lambda p: p.update(path=[[0, 0, 0, 0]]), DIRECTIONS),     # malformed path
    (None, lambda p: p.pop('path'), DIRECTIONS),
    (None, None, [1, -1, 1]),                     # consistent but shortened F/R/F run
    (None, None, [1, -1, 1, -1, 1]),              # consistent but extra cusp
], ids=['report-directions', 'report-cusp-missing', 'report-cusp-direction', 'report-pose',
        'path-pose', 'path-cusp-meta', 'path-directions', 'path-segments', 'path-shortened',
        'path-malformed', 'path-missing', 'shortened-run', 'extra-cusp-run'])
def test_path_and_reported_cusps_must_agree(mutate, path_mutate, directions):
    checks, detail = evaluate('active_full', mutate, path_mutate, directions)
    assert checks['path_cusps_consistent'] is False
    assert checks['cusp_horizons'] is checks['cusp_transitions'] is False
    assert detail['last_segment'] is None


@pytest.mark.parametrize('stage,change', [
    ('active_segment01', {'active_through_segment': 2}),
    ('active_full', {'active_through_segment': 2}),
    ('shadow', {'parking_controller_mode': 'nmpc_parking_active'}),
    ('active_segment0', {'parking_controller_mode': 'parking_follower'}),
])
def test_stage_scope_must_match_recorded_run(stage, change):
    checks, _ = evaluate(stage, lambda r, rows, tel: r.update(change))
    assert checks['stage_scope'] is False


def test_path_directions_reuse_supervisor_split():
    path = [[0, 0, 0, 1], [0, 0, 0, -1], [1, 0, 0, -1], [2, 0, 0, -1],
            [1.5, 0, 0, 1], [1.0, 0, 0, 1], [1.0, 0, 0, -1], [0.5, 0, 0, -1]]
    assert path_directions(path) == [-1, 1, -1]
    with pytest.raises(ValueError):
        path_directions([[0, 0, 0, 0]])


# Real accepted runs (read only). Set NMPC_TEST_RESULTS to a relocated archive.
ARCHIVES = Path(os.environ.get('NMPC_TEST_RESULTS', ROOT / 'results')).resolve()
ACCEPTED = {
    'shadow': 'shadow/20261110T183946_695633Z',
    'active_segment0': 'active_segment0/20261110T184220_275703Z',
    'active_segment01': 'active_segment01/20261110T184321_588108Z',
    'active_segment012': 'active_segment012/20261110T184434_866134Z',
    'active_full': 'active_full/20261110T184556_872891Z',
}


def accepted(stage):
    stage_dir = ARCHIVES / 'nmpc_parking' / ACCEPTED[stage]
    if not (stage_dir / 'validation.yaml').is_file():
        pytest.skip('mount the Nov 2026 evidence archive')
    parking, = (stage_dir / 'parking').iterdir()
    return stage_dir, parking


def digest(directory):
    return {p.relative_to(directory): hashlib.sha256(p.read_bytes()).hexdigest()
            for p in directory.rglob('*') if p.is_file()}


@pytest.mark.parametrize('stage', STAGES)
def test_real_accepted_run_replays_pass_with_strict_cusps(stage):
    stage_dir, parking = accepted(stage)
    before = digest(stage_dir)
    result = analyze(ROOT, parking, stage, replay=True)
    assert digest(stage_dir) == before
    assert yaml.safe_load((stage_dir / 'validation.yaml').read_text())['status'] == 'PASS'
    assert result['status'] == 'PASS', [k for k, v in result['checks'].items() if not v]
    assert result['evidence_kind'] == 'historical_replay' and 'source_identity' not in result
    assert result['source_receipt']['problems'] == [] and not result['source_receipt'][
        'absent_python']
    assert result['source_receipt']['python_snapshot'] == 'VERIFIED'
    assert (result['weight_mode'], result['adaptive_shadow']) == ('fixed', True)
    assert result['checks']['weight_mode_measured'] and result['checks'][
        'standalone_fixed_weights']
    horizons, transitions = EXPECTED[stage]
    assert result['cusp_scope']['expected_cusp_segments'] == horizons
    assert [t['segment'] for t in result['cusp_transitions']] == transitions
    assert all(result['checks'][k] for k in ('path_cusps_consistent', 'stage_scope',
                                             'frame_integrity', 'cusp_horizons',
                                             'cusp_transitions'))


def test_real_historical_cusp_failure_stays_failed():
    stage_dir = ARCHIVES / 'nmpc_parking/active_full/20261109T143317_473764Z'
    if not stage_dir.is_dir():
        pytest.skip('mount the Nov 2026 evidence archive')
    parking, = (stage_dir / 'parking').iterdir()
    result = analyze(ROOT, parking, 'active_full', replay=True)
    assert result['status'] == 'FAILED'
    assert result['checks']['cusp_transitions'] is False
    assert result['checks']['cusp_horizons'] is False


DATA = ('result.yaml', 'nmpc_summary.yaml', 'parking_control.csv', 'telemetry.csv',
        'parking_predictions.jsonl', 'path.yaml', 'parking_publications.csv',
        'nmpc_source_sha256.json', 'context.csv')


def relocated(tmp_path, parking, *, snapshot=True):
    folder = tmp_path / parking.name
    folder.mkdir(parents=True)
    for name in DATA:
        if (parking / name).is_file():
            shutil.copyfile(parking / name, folder / name)
    if snapshot:
        shutil.copytree(parking / 'nmpc_source', folder / 'nmpc_source')
    return folder


def test_replay_snapshot_is_strict_and_never_live(tmp_path):
    _, parking = accepted('active_full')
    folder = relocated(tmp_path, parking)
    assert analyze(ROOT, folder, 'active_full', replay=True)['status'] == 'PASS'
    for path in (folder / 'nmpc_source').rglob('*.py'):          # data-only archive
        path.unlink()
    stripped = analyze(ROOT, folder, 'active_full', replay=True)
    assert stripped['status'] == 'PASS' and stripped['source_receipt']['absent_python']
    assert stripped['source_receipt']['python_snapshot'] == 'NOT_PROVIDED_UNVERIFIABLE'
    assert stripped['source_receipt']['python_snapshot_note'].startswith('미제공/확인 불가')
    assert stripped['source_receipt']['verified_files'] > 0
    (folder / 'nmpc_source/configs/nmpc_shadow.yaml').write_text('tampered: true\n')
    tampered = analyze(ROOT, folder, 'active_full', replay=True)
    assert tampered['status'] == 'FAILED'
    assert tampered['checks']['historical_source_receipt'] is False
    for name in ('telemetry.csv', 'path.yaml', 'nmpc_source_sha256.json'):
        broken = relocated(tmp_path / name, parking)
        (broken / name).unlink()
        missing = analyze(ROOT, broken, 'active_full', replay=True)
        assert missing['status'] == 'FAILED' and missing['checks'] == {'inputs_present': False}


def test_live_analysis_requires_current_parking_source(tmp_path):
    pytest.importorskip('ament_index_python', reason='source ROS 2 (ament index) first')
    from nmpc_source_identity import source_identity, write_snapshot

    _, parking = accepted('active_full')
    legacy = analyze(ROOT, parking, 'active_full')
    assert legacy['evidence_kind'] == 'live' and legacy['status'] == 'FAILED'
    # Old source, and no requested weight mode recorded next to the measured one.
    assert [k for k, v in legacy['checks'].items() if not v] == [
        'current_source', 'weight_mode_measured']
    assert legacy['source_identity'] != source_identity(ROOT, 'parking')
    folder = relocated(tmp_path, parking, snapshot=False)
    receipt = write_snapshot(ROOT, 'parking', folder / 'nmpc_source')
    (folder / 'nmpc_source_sha256.json').write_text(json.dumps(receipt, indent=2))
    request(folder, 'fixed', True)
    live = analyze(ROOT, folder, 'active_full')
    assert live['status'] == 'PASS', [k for k, v in live['checks'].items() if not v]
    assert live['source_identity'] == source_identity(ROOT, 'parking')
    py = next(iter(sorted(k for k in receipt if k.endswith('.py'))))
    (folder / 'nmpc_source' / py).unlink()                       # live never tolerates absence
    assert analyze(ROOT, folder, 'active_full')['checks']['current_source'] is False
    stale = copy.deepcopy(receipt)
    stale['scripts/nmpc_parking_validation.py'] = '0' * 64
    (folder / 'nmpc_source_sha256.json').write_text(json.dumps(stale))
    assert analyze(ROOT, folder, 'active_full')['checks']['current_source'] is False


def request(folder, weight_mode, shadow, **result):
    """Record the requested weight mode as run_parking now does (copies only)."""
    document = yaml.safe_load((folder / 'result.yaml').read_text())
    document.update(weight_mode=weight_mode, adaptive_shadow=shadow, **result)
    (folder / 'result.yaml').write_text(yaml.safe_dump(document, sort_keys=False))


def edit_context(folder, change):
    with (folder / 'context.csv').open() as stream:
        reader = csv.DictReader(stream)
        fields, rows = reader.fieldnames, list(reader)
    changed = change(rows)
    rows = rows if changed is None else changed
    with (folder / 'context.csv').open('w', newline='') as stream:
        writer = csv.DictWriter(stream, fields)
        writer.writeheader()
        writer.writerows(rows)


def live_copy(tmp_path, parking, mode, shadow, **result):
    from nmpc_source_identity import write_snapshot

    folder = relocated(tmp_path, parking, snapshot=False)
    receipt = write_snapshot(ROOT, 'parking', folder / 'nmpc_source')
    (folder / 'nmpc_source_sha256.json').write_text(json.dumps(receipt, indent=2))
    request(folder, mode, shadow, **result)
    return folder


def set_all(**values):
    def change(rows):
        for r in rows:
            r.update(values)
    return change


adaptive_rows = set_all(weight_mode='adaptive', adaptive_shadow='False')


@pytest.mark.parametrize('result,change,failed', [
    ({'weight_mode': 'adaptive', 'adaptive_shadow': False}, None,      # request != measured
     ['weight_mode_measured']),
    ({'weight_mode': 'adaptive', 'adaptive_shadow': False}, adaptive_rows,  # adaptive standalone
     ['standalone_fixed_weights']),
    ({}, lambda rows: rows[:-1], ['weight_mode_measured']),               # unbound context
    ({}, lambda rows: rows[0].update(weight_mode='adaptive'),             # mixed modes
     ['weight_mode_measured', 'standalone_fixed_weights']),
    ({}, lambda rows: rows[5].update(actual_beta='0.5'),                  # fixed, but beta
     ['weight_mode_measured', 'standalone_fixed_weights']),
    ({}, set_all(adaptive_shadow='1'),                                    # non-boolean flag
     ['weight_mode_measured', 'standalone_fixed_weights']),
], ids=['request-mismatch', 'adaptive-standalone', 'unbound', 'mixed', 'fixed-beta',
        'shadow-flag'])
def test_live_standalone_weight_mode_is_measured_and_fixed(tmp_path, result, change, failed):
    pytest.importorskip('ament_index_python', reason='source ROS 2 (ament index) first')
    _, parking = accepted('active_full')
    folder = live_copy(tmp_path, parking, 'fixed', True)
    good = analyze(ROOT, folder, 'active_full')
    assert good['status'] == 'PASS', [k for k, v in good['checks'].items() if not v]
    assert (good['weight_mode'], good['adaptive_shadow']) == ('fixed', True)
    if result:
        request(folder, result['weight_mode'], result['adaptive_shadow'])
    if change:
        edit_context(folder, change)
    bad = analyze(ROOT, folder, 'active_full')
    assert bad['status'] == 'FAILED'
    assert [k for k, v in bad['checks'].items() if not v] == failed
    (folder / 'context.csv').unlink()
    assert analyze(ROOT, folder, 'active_full')['checks'] == {'inputs_present': False}


MISSION_ADAPTIVE = ('main_full_mission/mission_20261111T143245_740593Z/parking/'
                    '20261111T143254_790510Z')


def test_integrated_adaptive_handoff_parking_is_not_failed_for_adaptive(tmp_path):
    """Lead audit_mission calls analyze(..., 'active_full', replay=False) on this."""
    pytest.importorskip('ament_index_python', reason='source ROS 2 (ament index) first')
    parking = ARCHIVES / MISSION_ADAPTIVE
    if not (parking / 'context.csv').is_file():
        pytest.skip('mount the Nov 2026 evidence archive')
    historical = analyze(ROOT, parking, 'active_full', replay=True)
    assert historical['status'] == 'PASS'
    assert (historical['weight_mode'], historical['adaptive_shadow']) == ('adaptive', False)
    assert 'standalone_fixed_weights' not in historical['checks']
    folder = live_copy(tmp_path, parking, 'adaptive', False)
    live = analyze(ROOT, folder, 'active_full')
    assert live['status'] == 'PASS', [k for k, v in live['checks'].items() if not v]
    assert (live['weight_mode'], live['adaptive_shadow']) == ('adaptive', False)
    request(folder, 'adaptive', False, mode='drive')     # same data as a standalone run
    standalone = analyze(ROOT, folder, 'active_full')
    assert [k for k, v in standalone['checks'].items() if not v] == ['standalone_fixed_weights']


def test_legacy_replay_without_context_reports_unrecorded_mode():
    stage_dir = ARCHIVES / 'nmpc_parking/active_full/20261110T141208_339893Z'
    if not stage_dir.is_dir():
        pytest.skip('mount the Nov 2026 evidence archive')
    parking, = (stage_dir / 'parking').iterdir()
    assert not (parking / 'context.csv').exists()
    result = analyze(ROOT, parking, 'active_full', replay=True)
    assert result['status'] == 'PASS'
    assert result['weight_mode'] is result['adaptive_shadow'] is None
    assert result['weight_evidence']['note'].startswith('미기록')
    assert result['weight_evidence']['context_logger_in_receipt'] is False
    assert 'weight_mode_measured' not in result['checks']


def test_replay_of_context_logging_version_requires_its_context_log(tmp_path):
    """A deleted Nov 10 context.csv is not mistaken for a legacy run."""
    _, parking = accepted('active_full')
    folder = relocated(tmp_path, parking)
    replayed = analyze(ROOT, folder, 'active_full', replay=True)
    assert replayed['status'] == 'PASS'
    assert replayed['weight_evidence']['context_logger_in_receipt'] is True
    (folder / 'context.csv').unlink()
    deleted = analyze(ROOT, folder, 'active_full', replay=True)
    assert deleted['status'] == 'FAILED' and deleted['weight_mode'] is None
    assert [k for k, v in deleted['checks'].items() if not v] == ['weight_mode_measured']
    assert 'note' not in deleted['weight_evidence']
