"""Final-demo readiness: pure evaluation of synthetic pre-start observations."""
import copy
import json
import math
import sys
from pathlib import Path
from types import SimpleNamespace as NS

import pytest

ROOT = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(ROOT / 'scripts'), str(ROOT / 'ros2_ws/src/project_support')]

import final_demo_readiness as fr  # noqa: E402,I100,I201
from main_mission_diagnostics import TRAJECTORY_TOPICS, stale_reasons  # noqa: E402,I100,I201
from project_support.scenarios import load_scenario  # noqa: E402,I100,I201

SCENARIO = load_scenario(fr.SCENARIO_FILE, fr.SCENARIO)
START = SCENARIO['start_pose']
EGO = 138


def ego(**override):
    """Return a stopped forward ego at the scenario start, with overrides."""
    state = {'x': START['x'], 'y': START['y'], 'z': .05, 'yaw': START['yaw'],
             'speed_mps': 0., 'angular_velocity': 0.,
             'control': {'reverse': False, 'gear': 0, 'manual_gear_shift': False,
                         'hand_brake': False, 'throttle': 0., 'brake': 1.}}
    state.update(override)
    return state


def good(mode='adaptive', hud=False):
    """Native pre-start state as recorded by the Adaptive handoff observer."""
    nmpc = mode != 'stock'
    nodes = [*fr.CORE_NODES, *fr.PLANNING_NODES, '/' + fr.SELF_NODE]
    nodes += ['/nmpc_road_gate'] if nmpc else []
    publishers = {t: [] for t in fr.MISSION_TOPICS}
    publishers.update({t: list(o) for t, o in fr.COMMON_OWNERS.items()})
    publishers.update({t: list(o) for t, o in
                       fr.MODE_OWNERS['nmpc_ready' if nmpc else 'stock'].items()})
    publishers.update({t: ['/writer'] for t in fr.SINGLE_WRITER})
    publishers.update({t: ['/planner'] for t in TRAJECTORY_TOPICS.values()})
    actors = [{'id': 1, 'type': 'traffic.traffic_light', 'role': '', 'parent': None},
              {'id': 2, 'type': 'spectator', 'role': '', 'parent': None},
              {'id': EGO, 'type': SCENARIO['vehicle'], 'role': 'ego_vehicle', 'parent': None},
              *({'id': 139 + i, 'type': kind, 'role': 'default', 'parent': EGO}
                for i, kind in enumerate(fr.INTERFACE_SENSORS))]
    publications = {'/' + fr.SELF_NODE: ['/parameter_events']}
    processes = {'carla_server': [{'pid': 10, 'exe': str(fr.EXPECTED_SERVER), 'cmdline': []}],
                 'port_2000_listeners': [10], 'mission_processes': [], 'hud_processes': [],
                 'stack_processes': []}
    if hud:
        nodes.append('/demo_hud')
        publications['/demo_hud'] = ['/parameter_events']
        actors += [{'id': 200, 'type': 'sensor.camera.rgb', 'role': 'demo_hud_rgb', 'parent': EGO},
                   {'id': 201, 'type': 'sensor.other.collision', 'role': 'demo_hud_collision',
                    'parent': EGO}]
        processes['hud_processes'] = [{'pid': 30, 'cmdline': ['python3', 'demo_hud']}]
    identity = {s: f'nmpc-source-v2:{s}:sha256:' + '0' * 64 for s in fr.SCOPES}

    def stream(value, age=.02, count=20):
        """One observed stream."""
        return {'count': count, 'value': value, 'receipt_age_s': age}

    streams = {
        'clock': dict(stream({'clock': 22.65}), values=[20. + .05 * i for i in range(54)]),
        'state': stream({'stamp': 22.65, 'x': START['x'], 'y': START['y'], 'speed': 0.,
                         'yaw': START['yaw']}),
        'gear': stream({'stamp': 22.65, 'report': fr.GEAR_DRIVE}),
        'engage': stream({'stamp': 22.6, 'engage': False}),
        'route_state': stream({'stamp': 1., 'state': fr.ROUTE_UNSET}, age=3., count=1),
        'trajectory': {'count': 0, 'value': None, 'receipt_age_s': None},
        'signals': stream({'stamp': 22.6, 'groups': 2}),
        'bridge': stream({'ready': True, 'signals': []}, age=.4, count=3),
        'road_owner': stream({'owner': 'Stock', 'engaged': False, 'phase': 'WAIT_START',
                              'failed': None, 'forwarded': {'Stock': 0, 'NMPC': 0},
                              'last_rejection': None, 'owner_epoch': 0, 'pid': 77488}),
        'parking': {'count': 0, 'value': None, 'receipt_age_s': None},
    }
    if not nmpc:
        streams['road_owner'] = {'count': 0, 'value': None, 'receipt_age_s': None}
    return {
        'identity': {'start': identity, 'end': dict(identity), 'errors': {}},
        'proofs': {'parking_active_full': {'path': 'p.yaml'}, 'road_stage_E': {'path': 'e.yaml'},
                   'full_adaptive_shadow': {'path': 's.yaml'}},
        'native_reference_gates': {'pre_engage_trajectory_ready': True,
                                   'main_stale_watchdog': True},
        'processes': processes,
        'carla': {'map': 'Town05', 'world_id': 7, 'synchronous_mode': True,
                  'fixed_delta_seconds': .05, 'frame_start': 6549, 'frame_end': 6609,
                  'elapsed_start': 39.3, 'elapsed_end': 42.3, 'actors': actors,
                  'vehicles': [{'id': EGO, 'model': SCENARIO['vehicle'], 'role': 'ego_vehicle',
                                'speed_mps': 0.}],
                  'ego_start': ego(), 'ego_end': ego()},
        'carla_rpc': ['get_world'],
        'ros': {'window_s': 3., 'ros_start': 19.65, 'ros_end': 22.65, 'streams': streams,
                'trajectory': {'point_count': 0, 'receipt_age_s': None, 'header_age_s': None},
                'graph': {'nodes': nodes, 'publishers': publishers,
                          'services': [*fr.COMMON_SERVICES, *fr.NMPC_SERVICES],
                          'publications_by_node': publications}},
    }


def run(obs, mode='adaptive', requested='pre-route'):
    """Evaluate one observation with the native stale watchdog."""
    checks, phase = fr.evaluate(obs, mode, START, SCENARIO['vehicle'],
                                TRAJECTORY_TOPICS, stale_reasons, requested)
    status, meaning, failures = fr.verdict(checks, phase)
    return status, phase, checks, failures, meaning


def preview(obs=None):
    """Turn a pre-route observation into a fresh stationary preview route."""
    obs = obs or good(hud=True)
    streams = obs['ros']['streams']
    streams['applied'] = {'count': 30, 'receipt_age_s': .049,
                          'value': {'acceleration': -1.5, 'steering': 0.}}
    streams['route_state'] = {'count': 1, 'value': {'stamp': 10., 'state': fr.ROUTE_SET},
                              'receipt_age_s': 3.}
    streams['trajectory'] = {'count': 30, 'value': {'stamp': 22.6, 'points': 80},
                             'receipt_age_s': .05}
    obs['ros']['trajectory'] = {'point_count': 80, 'receipt_age_s': .05, 'header_age_s': .05}
    obs['ros']['preview'] = {'native_pre_engage_gate': True, 'route_uuid': 'ab' * 16,
                             'route_set_stamp': 10., 'goal_error_m': 0., 'nearest_m': .3,
                             'max_velocity_mps': 3.1, 'header_after_route_s': 12.6}
    return obs


def failed(checks):
    """Names of failed checks."""
    return {name for name, check in checks.items() if not check['ok']}


@pytest.mark.parametrize('mode', fr.MODES)
def test_native_pre_start_passes_only_as_pre_route_scope(mode):
    """PASS means pre-start only; the reference is explicitly deferred."""
    status, phase, checks, failures, meaning = run(good(mode), mode)
    assert (status, phase, failures) == ('PASS', 'PRE_ROUTE', [])
    reference = checks['reference_phase']
    assert reference['status'] == 'NOT_PUBLISHED_BEFORE_ROUTE'
    assert reference['measured_now'] is False and reference['enforced_after_route_by']
    assert meaning.startswith('PRE_ROUTE_PASS') and 'not measured' in meaning
    assert 'READY' not in meaning.replace('NOT_READY', '')
    assert ('road_owner' in checks) is (mode != 'stock')


def test_route_present_measures_reference_but_is_not_a_pre_start_pass():
    """A latched route is measured but is not a fresh pre-start stack."""
    obs = good()
    obs['ros']['streams']['route_state']['value']['state'] = 2
    obs['ros']['streams']['trajectory']['count'] = 30
    obs['ros']['trajectory'] = {'point_count': 80, 'receipt_age_s': .05, 'header_age_s': 2.5}
    status, phase, checks, _, _ = run(obs)
    reference = checks['reference_phase']
    assert (status, phase) == ('FAIL', 'ROUTE_PRESENT')
    assert reference['measured_now'] is True and reference['status'] == 'STALE'
    assert reference['stale_reasons'] == ['header_age_s']   # native 2 s watchdog


@pytest.mark.parametrize('route,count,phase', [(None, 0, 'UNKNOWN'), (1, 3, 'INCONSISTENT')])
def test_missing_route_api_or_trajectory_without_route_fails(route, count, phase):
    """An unready route API or a pre-route trajectory fails closed."""
    obs = good()
    obs['ros']['streams']['route_state']['value'] = None if route is None else {'state': route}
    obs['ros']['streams']['trajectory']['count'] = count
    status, got, checks, _, _ = run(obs)
    assert (status, got, failed(checks)) == ('FAIL', phase, {'reference_phase'})


def test_missing_native_post_route_gate_is_not_assumed():
    """The deferred reference needs the native gate in the current source."""
    obs = good()
    obs['native_reference_gates']['pre_engage_trajectory_ready'] = False
    assert failed(run(obs)[2]) == {'reference_phase'}


@pytest.mark.parametrize('topic,writers', [
    ('/control/command/actuation_cmd', ['/autoware_raw_vehicle_cmd_converter'] * 2),
    ('/autoware/engage', ['/baseline_manager']),
    ('/project/nmpc/active/control_cmd', ['/nmpc_road_controller']),
    ('/trajectory_follower/control_cmd', ['/trajectory_follower']),
    ('/clock', ['/autoware_carla_interface', '/other']),
])
def test_publisher_ownership_is_exact(topic, writers):
    """Duplicate, missing or mission writers fail the ownership check."""
    obs = good()
    obs['ros']['graph']['publishers'][topic] = writers
    assert failed(run(obs)[2]) == {'control_ownership'}


def test_stock_mode_rejects_nmpc_ready_topology_and_needs_no_proofs():
    """Stock needs the Stock topology and no NMPC proofs."""
    obs = good('adaptive')
    obs['proofs'] = {}
    status, _, checks, _, _ = run(obs, 'stock')
    assert failed(checks) == {'control_ownership'}
    assert checks['prerequisite_proofs']['ok']


@pytest.mark.parametrize('mode,missing', [('adaptive', 'full_adaptive_shadow'),
                                          ('fixed', 'road_stage_E'),
                                          ('adaptive', 'parking_active_full')])
def test_native_prerequisite_proofs_are_required(mode, missing):
    """Each mode requires its native current-source live proofs."""
    obs = good(mode)
    obs['proofs'][missing] = {'path': None, 'error': 'RuntimeError: missing'}
    checks = run(obs, mode)[2]
    assert failed(checks) == {'prerequisite_proofs'}
    assert missing in checks['prerequisite_proofs']['reasons'][0]


def test_identity_change_during_check_fails():
    """Sources must not change while the check runs."""
    obs = good()
    obs['identity']['end']['full'] = 'changed'
    assert failed(run(obs)[2]) == {'source_identity'}


@pytest.mark.parametrize('control,report', [
    ({'reverse': True, 'gear': -1}, fr.GEAR_DRIVE),
    ({'manual_gear_shift': True, 'gear': 1}, fr.GEAR_DRIVE),
    ({}, 20),   # GearReport.REVERSE measured by ROS
])
def test_gear_requires_measured_forward_without_parking_ownership(control, report):
    """Forward gear measured in CARLA and ROS; parking ownership off."""
    obs = good()
    obs['carla']['ego_end']['control'].update(control)
    obs['ros']['streams']['gear']['value']['report'] = report
    assert failed(run(obs)[2]) == {'gear'}


@pytest.mark.parametrize('override', [
    {'speed_mps': .06}, {'angular_velocity': .2}, {'x': START['x'] + .6},
    {'yaw': START['yaw'] + .06},
    # Physical yaw: a body reversed by pi is never accepted as the start pose.
    {'yaw': START['yaw'] + math.pi},
])
def test_ego_must_be_stopped_at_the_scenario_start(override):
    """Stopped, settled ego at the start pose with its physical heading."""
    obs = good()
    obs['carla']['ego_end'] = ego(**override)
    assert failed(run(obs)[2]) == {'ego'}


def test_extra_vehicle_and_leftover_actors_fail():
    """Unowned vehicles, sensors, props and duplicates fail."""
    obs = good()
    obs['carla']['vehicles'].append({'id': 300, 'model': 'vehicle.audi.tt',
                                     'role': 'parking_static_left'})
    assert failed(run(obs)[2]) == {'ego'}
    obs = good()
    obs['carla']['actors'] += [
        {'id': 301, 'type': 'sensor.other.collision', 'role': 'default', 'parent': EGO},
        {'id': 302, 'type': 'static.prop.streetbarrier', 'role': '', 'parent': None},
        {'id': 303, 'type': 'sensor.lidar.ray_cast', 'role': 'default', 'parent': EGO}]
    reasons = run(obs)[2]['actors']['reasons']
    assert len(reasons) == 3 and any('duplicate interface' in r for r in reasons)


def test_clock_and_odometry_must_be_advancing_and_fresh():
    """Clock and frames advance; odometry is fresh by receipt and header."""
    obs = good()
    obs['ros']['streams']['clock']['values'] = [20.] * 10
    assert failed(run(obs)[2]) == {'clock'}
    obs = good()
    obs['carla']['frame_end'] = obs['carla']['frame_start']
    assert failed(run(obs)[2]) == {'carla_world'}
    obs = good()
    obs['ros']['streams']['state']['receipt_age_s'] = .6
    assert failed(run(obs)[2]) == {'odometry'}
    obs = good()
    obs['ros']['streams']['state']['value']['stamp'] = 22.0   # header 0.65 s old
    assert failed(run(obs)[2]) == {'odometry'}


def test_engaged_or_stale_gate_fails():
    """The gate must be live and disengaged, not only latched."""
    obs = good()
    obs['ros']['streams']['engage']['value']['engage'] = True
    assert failed(run(obs)[2]) == {'disengaged'}
    obs = good()
    obs['ros']['streams']['engage']['receipt_age_s'] = 3.   # only the latched sample
    assert failed(run(obs)[2]) == {'disengaged'}


@pytest.mark.parametrize('key,value', [('owner_epoch', 2), ('phase', 'PARKED'),
                                       ('failed', 'STALE_STATE'), ('owner', 'NMPC')])
def test_reused_or_failed_road_owner_is_not_a_fresh_stack(key, value):
    """Only a fresh, Stock-owned, unfailed router is accepted."""
    obs = good()
    obs['ros']['streams']['road_owner']['value'][key] = value
    assert failed(run(obs)[2]) == {'road_owner'}


def test_hud_is_display_only_and_owns_only_its_attached_sensors():
    """HUD writes no topic, owns ego-attached sensors, leaves no orphan."""
    status, _, checks, _, _ = run(good(hud=True))
    assert status == 'PASS' and checks['hud_separation']['camera_attached'] is True
    obs = good(hud=True)
    obs['ros']['graph']['publications_by_node']['/demo_hud'].append('/autoware/engage')
    assert failed(run(obs)[2]) == {'hud_separation'}
    obs = good(hud=True)
    obs['carla']['actors'][-1]['parent'] = 999
    assert failed(run(obs)[2]) == {'hud_separation'}
    obs = good(hud=True)   # HUD stopped without destroying its sensors
    obs['ros']['graph']['nodes'].remove('/demo_hud')
    obs['processes']['hud_processes'] = []
    assert failed(run(obs)[2]) == {'hud_separation'}
    obs = good(hud=True)
    obs['ros']['graph']['nodes'].append('/demo_hud')
    assert failed(run(obs)[2]) == {'hud_separation'}


def test_mission_already_running_or_wrong_server_fails():
    """No mission process and a single expected CARLA server."""
    obs = good()
    obs['processes']['mission_processes'] = [
        {'pid': 5, 'cmdline': ['python3', 'run_nmpc_active.py']}]
    assert failed(run(obs)[2]) == {'processes'}
    obs = good()
    obs['processes']['port_2000_listeners'] = [11]
    assert failed(run(obs)[2]) == {'processes'}


def test_planning_components_services_and_signals_are_required():
    """Planner components, topics, services and signals are present."""
    for mutate in (
        lambda o: o['ros']['graph']['nodes'].remove(fr.PLANNING_NODES[7]),
        lambda o: o['ros']['graph']['services'].remove('/api/routing/set_route_points'),
        lambda o: o['ros']['graph']['publishers'].update(
            {TRAJECTORY_TOPICS['smoother_output']: []}),
        lambda o: o['ros']['streams']['bridge']['value'].update(ready=False),
    ):
        obs = good()
        mutate(obs)
        assert failed(run(obs)[2]) == {'planning_stack'}


def test_collection_error_and_empty_observation_fail_closed():
    """Missing observations never produce PASS."""
    status, phase, checks, failures, meaning = run({'collection_error': 'ImportError: rclpy'})
    assert status == 'FAIL' and phase == 'UNKNOWN' and 'collection' in failed(checks)
    assert meaning.startswith('NOT_READY')


@pytest.mark.parametrize('cmdline,kind', [
    (['python3', 'scripts/main_full_mission.py', 'stack', '--controller-mode', 'nmpc_active'],
     'stack'),
    (['python3', 'scripts/main_full_mission.py', 'mission'], 'mission'),
    (['python3', 'scripts/main_full_mission.py', 'mission', '--validate-args'], None),
    (['/usr/bin/python3', '/opt/ros/humble/bin/ros2', 'launch', 'project_support',
      'experiment.launch.py'], 'mission'),
    (['/usr/bin/python3', '/x/lib/project_support/baseline_manager', '--ros-args'], 'mission'),
    (['/usr/bin/python3', '/x/lib/project_support/demo_hud', '--ros-args'], 'hud'),
    (['/home/u/carla/CarlaUE4/Binaries/Linux/CarlaUE4-Linux-Shipping', 'CarlaUE4'],
     'carla_server'),
    (['bash', '-c', 'bash scripts/run_full_mission_main.sh mission'], None),
    (['python3', 'scripts/midterm_rehearsal_probe.py', 'observe'], None),
])
def test_process_classification_uses_program_names_only(cmdline, kind):
    """Program basenames classify processes; inline shell text is ignored."""
    assert fr.classify_process(cmdline, set(), 42) == kind


def test_own_ancestors_are_never_classified():
    """The caller chain is not mistaken for a mission."""
    assert fr.classify_process(['python3', 'run_nmpc_active.py'], {42}, 42) is None


def test_existing_output_is_never_overwritten(tmp_path, capsys):
    """Existing evidence is preserved and the run fails."""
    target = tmp_path / 'readiness.json'
    target.write_text('{"keep": true}')
    assert fr.main(['--output', str(target)]) == 2
    assert json.loads(target.read_text()) == {'keep': True}
    assert 'not overwritten' in capsys.readouterr().err


def test_timeout_shorter_than_the_window_is_rejected(tmp_path):
    """A timeout below the observation window is a usage error."""
    with pytest.raises(SystemExit):
        fr.main(['--output', str(tmp_path / 'r.json'), '--timeout', '1'])
    assert not (tmp_path / 'r.json').exists()


def test_report_is_strict_json():
    """Non-finite values serialize as null."""
    obs = copy.deepcopy(good())
    obs['ros']['ros_end'] = math.nan
    json.dumps(fr.jsonable(obs), allow_nan=False)


def test_ready_phase_measures_the_actual_preview_reference():
    """A fresh preview passes only as the explicit stationary-preview phase."""
    status, phase, checks, failures, meaning = run(preview(), requested='ready')
    reference = checks['reference_phase']
    assert (status, phase, failures) == ('PASS', 'STATIONARY_ROUTE_PREVIEW', [])
    assert reference['measured_now'] is True and reference['status'] == 'FRESH'
    assert reference['stale_reasons'] == [] and reference['after_start']
    assert meaning.startswith('STATIONARY_PREVIEW_PASS')


@pytest.mark.parametrize('mutate', [
    lambda o: o['ros']['streams']['route_state']['value'].update(state=fr.ROUTE_UNSET),
    lambda o: (o['ros']['streams']['route_state']['value'].update(state=fr.ROUTE_UNSET),
               o['ros']['streams']['trajectory'].update(count=0)),
    lambda o: o['ros']['trajectory'].update(header_age_s=2.5),
    lambda o: o['ros']['trajectory'].update(receipt_age_s=2.5),
    lambda o: o['ros']['streams']['trajectory'].update(count=1),
    lambda o: o['ros']['preview'].update(native_pre_engage_gate=False),
    lambda o: o.update(preview_receipt={'uuid': 'cd' * 16}),
    lambda o: o.update(preview_receipt={'error': 'unreadable receipt'}),
])
def test_ready_phase_rejects_missing_stale_or_foreign_reference(mutate):
    """Unset, stale, unrepublished, natively rejected or foreign routes fail."""
    obs = preview()
    mutate(obs)
    status, _, checks, _, _ = run(obs, requested='ready')
    assert status == 'FAIL' and failed(checks) <= {'reference_phase'}
    assert checks['reference_phase'].get('status') != 'FRESH'


def test_ready_phase_accepts_the_matching_session_receipt():
    """The receipt of this session's preview route is accepted."""
    obs = preview()
    obs['preview_receipt'] = {'uuid': 'ab' * 16}
    assert run(obs, requested='ready')[0] == 'PASS'


def test_pre_route_phase_rejects_a_preview_route():
    """The pre-route phase never accepts a latched route."""
    status, phase, _, _, _ = run(preview())
    assert (status, phase) == ('FAIL', 'ROUTE_PRESENT')


def _messages(route_goal=(0., 0.), stamp=10.5, offset=0., velocity=2.):
    def stamp_of(value):
        return NS(sec=int(value), nanosec=int(round((value - int(value)) * 1e9)))
    points = [NS(pose=NS(position=NS(x=offset + i, y=0.)), longitudinal_velocity_mps=velocity)
              for i in range(5)]
    return NS(trajectory=NS(header=NS(stamp=stamp_of(stamp)), points=points),
              route=NS(uuid=NS(uuid=list(range(16))), goal_pose=NS(position=NS(
                  x=route_goal[0], y=route_goal[1]))),
              odometry=NS(pose=NS(pose=NS(position=NS(x=0., y=0.)))),
              streams={'route_state': {'value': {'state': fr.ROUTE_SET, 'stamp': 10.}}})


@pytest.mark.parametrize('kwargs,accepted', [
    ({}, True), ({'stamp': 10.2}, False), ({'offset': 3.5}, False),
    ({'velocity': 0.}, False), ({'route_goal': (2.5, 0.)}, False)])
def test_preview_uses_the_native_pre_engage_predicate(kwargs, accepted):
    """BaselineManager.trajectory_ready itself decides, on a side-effect-free stand-in."""
    pytest.importorskip('project_support.baseline_manager')
    details = fr.preview_measurement(_messages(**kwargs), {'x': 0., 'y': 0.})
    assert details['native_pre_engage_gate'] is accepted
    assert details['route_uuid'] == bytes(range(16)).hex()


def test_preview_receipt_requires_ready_phase(tmp_path):
    """A receipt has no meaning before the preview route exists."""
    with pytest.raises(SystemExit):
        fr.main(['--output', str(tmp_path / 'r.json'), '--preview-receipt', 'x.json'])



@pytest.mark.parametrize('key,value', [('count', 0), ('receipt_age_s', .301),
                                       ('value', {'acceleration': float('nan'), 'steering': 0.})])
def test_stationary_preview_requires_recent_gate_output(key, value):
    obs = preview()
    obs['ros']['streams']['applied'][key] = value
    assert 'stationary_gate_output' in failed(run(obs, requested='ready')[2])
