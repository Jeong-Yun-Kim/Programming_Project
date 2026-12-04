"""Stage-scoped cusp evidence: derived expectations, named failures, real accepted runs."""

import copy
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


def simulate(stage, directions=DIRECTIONS):
    """Simulate the supervisor: BRAKE .3 s, SHIFT request, actual gear, .2 s hold, FOLLOW."""
    full = stage in ('shadow', 'active_full')
    n = len(directions)
    last = n - 1 if full else STAGES.index(stage) - 1
    tel, ctl, requests, changes = [], [], [], []
    st = {'k': 0, 'x': 0.0, 'nmpc': 0, 'prev': None, 'progress': [0.0] * n}

    def tick(phase, v, gear, requested, seg):
        t = T0 + st['k'] * DT
        st['k'] += 1
        released = phase == 'FOLLOW' and st['prev'] == ('FOLLOW', seg)
        if released:
            st['nmpc'] = seg
        if phase == 'FOLLOW':
            st['progress'][seg] += abs(v) * DT
        st['x'] += v * DT
        tel.append({'frame': 1000 + st['k'], 'time_s': t, 'x': st['x'], 'y': 0.0, 'yaw': 0.0,
                    'speed_mps': abs(v), 'actual_gear': gear, 'signed_speed_mps': v,
                    'segment': seg, 'phase': phase, 'target_signed_speed_mps': v,
                    'throttle': 0.2 if phase == 'FOLLOW' else 0.0,
                    'brake': 0.0 if phase == 'FOLLOW' else 1.0, 'steer': 0.0,
                    'requested_gear': requested})
        nm = st['nmpc']
        remaining = LENGTH - st['progress'][nm]
        ctl.append({'sim_time': t, 'phase': 'FOLLOW' if released else 'SUPERVISOR_HOLD',
                    'segment_id': nm, 'direction': directions[nm], 'gear': gear,
                    'distance_to_cusp': remaining if nm < n - 1 else '',
                    'terminal_v_ref': 0.0 if remaining < 1.0 else 0.5,
                    'predicted_terminal_v': 0.0 if remaining < 1.0 else 0.4})
        st['prev'] = (phase, seg)
        return t

    def follow(seg):
        while st['progress'][seg] < LENGTH - 0.15:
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
    report = {
        'directions': list(directions),
        'segments': [{'segment_id': i, 'direction': d, 'length_m': LENGTH}
                     for i, d in enumerate(directions)],
        'cusps': [{'pose': [0.0, 0.0, 0.0], 'from_segment': i, 'to_segment': i + 1,
                   'from_direction': directions[i], 'to_direction': directions[i + 1]}
                  for i in range(n - 1)],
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

    return report, text(ctl), text(tel)


def evaluate(stage, mutate=None, directions=DIRECTIONS):
    report, rows, tel = simulate(stage)
    if mutate:
        mutate(report, rows, tel)
    return cusp_evidence(report, rows, tel, directions, stage)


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
    ('active_full', set_near(0, 0, terminal_v_ref='0.2')),    # nonzero terminal reference
    ('active_full', set_near(2, None, predicted_terminal_v='0.5')),
    ('active_segment012', set_near(2, -1, sim_time='99.0')),  # near sample before approach
], ids=['partial-missing', 'all-missing', 'scoped-final-missing', 'segment0-missing',
        'hold-only', 'direction', 'nan-terminal', 'inf-distance', 'terminal-ref',
        'terminal-speed', 'time-window'])
def test_cusp_horizon_failures(stage, mutate):
    checks, _ = evaluate(stage, mutate)
    assert checks['cusp_horizons'] is False


def swap_times(report, rows, tel):
    rows[10]['sim_time'], rows[11]['sim_time'] = rows[11]['sim_time'], rows[10]['sim_time']


@pytest.mark.parametrize('mutate', [
    lambda r, rows, tel: tel[20].update(frame=tel[19]['frame']),            # duplicate frame
    lambda r, rows, tel: tel[30].update(time_s=tel[29]['time_s']),          # stalled time
    swap_times,                                                            # reordered solves
    lambda r, rows, tel: rows[-1].update(segment_id='0'),                   # segment regression
    lambda r, rows, tel: tel[40].update(x='nan'),                           # non-finite pose
], ids=['duplicate-frame', 'stalled-time', 'reordered-control', 'segment-regression', 'nan-pose'])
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
], ids=['request-missing', 'request-duplicate', 'request-gear', 'moving-request',
        'unbraked-request', 'no-actual-change', 'extra-actual-change', 'short-hold',
        'confirmation-unlinked', 'confirmation-missing', 'follow-before-confirmation',
        'no-motion', 'follow-gear-mismatch'])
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


@pytest.mark.parametrize('mutate,directions', [
    (lambda r, rows, tel: r.update(directions=[1, -1, 1]), DIRECTIONS),
    (lambda r, rows, tel: r['cusps'].pop(), DIRECTIONS),
    (lambda r, rows, tel: r['cusps'][1].update(to_direction=-1), DIRECTIONS),
    (None, [1, -1, 1]),                                       # path disagrees with report
    (None, []),                                               # no executable path
], ids=['report-directions', 'cusp-missing', 'cusp-direction', 'path-mismatch', 'empty-path'])
def test_path_and_reported_cusps_must_agree(mutate, directions):
    checks, detail = evaluate('active_full', mutate, directions)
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
        'nmpc_source_sha256.json')


def relocated(tmp_path, parking, *, snapshot=True):
    folder = tmp_path / parking.name
    folder.mkdir(parents=True)
    for name in DATA:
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
    assert [k for k, v in legacy['checks'].items() if not v] == ['current_source']
    assert legacy['source_identity'] != source_identity(ROOT, 'parking')
    folder = relocated(tmp_path, parking, snapshot=False)
    receipt = write_snapshot(ROOT, 'parking', folder / 'nmpc_source')
    (folder / 'nmpc_source_sha256.json').write_text(json.dumps(receipt, indent=2))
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
