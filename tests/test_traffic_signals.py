"""Real installed message/map parsing plus isolated validation lifecycle tests."""
import copy
import math
from pathlib import Path
import sys
from types import SimpleNamespace

import pytest

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT/'ros2_ws/src/project_support'))
from project_support.traffic_signal_mapping import (
    load_mapping, sha256, SignalMap, tags, verify_mapping,
)
from project_support.traffic_signal_validation import Sequence, SignalOverride

MAPPING = ROOT/'configs/generated/traffic_signals/traffic_signal_mapping.yaml'


@pytest.fixture
def mapping():
    return load_mapping(MAPPING)


def test_map_input_from_relocated_checkout(tmp_path, monkeypatch):
    import shutil
    monkeypatch.syspath_prepend(str(ROOT / 'scripts'))
    import main_full_mission

    root = tmp_path / 'checkout'
    maps = root / MAPPING.parent.relative_to(ROOT)
    shutil.copytree(MAPPING.parent, maps, ignore=shutil.ignore_patterns('*.pcd'))
    document = load_mapping(maps / MAPPING.name)
    overlay = maps / 'Town05/lanelet2_map.osm'
    assert Path(document['map_path']) == overlay
    assert sha256(overlay) == document['map_sha256']
    run = tmp_path / 'stack'
    run.mkdir()
    pointcloud = tmp_path / 'external.pcd'
    monkeypatch.setattr(main_full_mission, 'ROOT', root)
    monkeypatch.setenv('TOWN05_POINTCLOUD_MAP', str(pointcloud))
    with pytest.raises(FileNotFoundError, match='Town05'):
        main_full_mission.stack_signal_map(run)
    pointcloud.write_bytes(b'sample')
    active = main_full_mission.stack_signal_map(run)
    assert (active / 'pointcloud_map.pcd').resolve() == pointcloud
    assert (active / overlay.name).resolve() == overlay


@pytest.mark.parametrize('state,constant', [('Red', 'RED'), ('Yellow', 'AMBER'), ('Green', 'GREEN'), ('Off', 'UNKNOWN'), ('Unknown', 'UNKNOWN'), ('invalid', 'UNKNOWN')])
def test_installed_message_conversion(state, constant):
    from project_support.carla_traffic_light_bridge import convert_state
    from autoware_perception_msgs.msg import TrafficLightElement as E
    import carla
    element = convert_state(getattr(carla.TrafficLightState, state, state))
    assert element.color == getattr(E, constant)
    assert element.shape == E.CIRCLE
    assert element.confidence == (0. if constant == 'UNKNOWN' else 1.)
    assert element.status == (E.UNKNOWN if constant == 'UNKNOWN' else E.SOLID_ON)


def test_both_ids_and_stamp(mapping):
    from project_support.carla_traffic_light_bridge import make_message
    from builtin_interfaces.msg import Time
    msg = make_message(mapping['signals'], {'2413': 'Red', '2395': 'Green'}, Time(sec=123))
    assert [g.traffic_light_group_id for g in msg.traffic_light_groups] == [35808, 35815]
    assert msg.stamp.sec == 123
    assert all(len(g.elements) == 1 and not g.predictions for g in msg.traffic_light_groups)


@pytest.mark.parametrize('oid,lane,reg', [('2413', 21960, 35808), ('2395', 22329, 35815)])
def test_geometry_mapping(mapping, oid, lane, reg):
    road = verify_mapping(mapping, mapping['map_path'])
    s = next(s for s in mapping['signals'] if s['opendrive_id'] == oid)
    match = road.regulatory_match(s['carla_stop_pose'], mapping['route_lanelet_ids'])
    assert match['lanelet_id'] == lane
    assert match['regulatory_id'] == match['publish_id'] == reg
    assert match['stop_line_error_m'] < .01
    wrong_direction = dict(s['carla_stop_pose'], yaw=s['carla_stop_pose']['yaw']+math.pi)
    with pytest.raises(ValueError, match='direction'):
        road.regulatory_match(wrong_direction, mapping['route_lanelet_ids'])
    with pytest.raises(ValueError):
        road.regulatory_match(s['carla_stop_pose'], [x for x in mapping['route_lanelet_ids'] if x != lane])


def test_original_map_and_existing_geometry_unchanged(mapping):
    original = SignalMap(mapping['source_map'])
    assert sha256(mapping['source_map']) == mapping['source_map_sha256']
    assert not [r for r in original.relations.values() if tags(r).get('subtype') == 'traffic_light']
    overlay = SignalMap(mapping['map_path'])
    for nid, node in original.nodes.items():
        assert node.attrib == overlay.nodes[nid].attrib
        assert tags(node) == tags(overlay.nodes[nid])
    for wid in original.ways:
        assert original.points(wid) == overlay.points(wid)
    for lid, lane in original.relations.items():
        assert original.bounds(lid) == overlay.bounds(lid)
        assert tags(lane) == tags(overlay.relations[lid])


def test_actual_lanelet_parser_accepts_regulations(mapping):
    import lanelet2
    # This checks OSM/regulatory parsing only. Autoware's Local projector uses
    # local_x/y; this standard Python UTM projector does not validate projection.
    road, errors = lanelet2.io.loadRobust(mapping['map_path'],
        lanelet2.projection.UtmProjector(lanelet2.io.Origin(0, 0)))
    assert not errors
    for s in mapping['signals']:
        reg = road.regulatoryElementLayer[s['regulatory_id']]
        assert isinstance(reg, lanelet2.core.TrafficLight)
        assert reg.stopLine.id == s['stop_line_id']
        assert reg.id in [r.id for r in road.laneletLayer[s['lanelet_id']].trafficLights()]


def test_wrong_map_rejected(mapping):
    with pytest.raises(ValueError, match='hash'):
        verify_mapping(mapping, mapping['source_map'])
    bad = copy.deepcopy(mapping)
    bad['signals'][0]['publish_id'] = 2413
    with pytest.raises(ValueError, match='mismatch'):
        verify_mapping(bad, mapping['map_path'])


def test_stable_stop_requires_evidence_and_near_stopline():
    s = Sequence()
    assert not s.red_sample(0, 90, 0, True)
    assert not s.red_sample(10, 3, 0, False)
    assert not s.red_sample(11, 3, 0, True)
    assert not s.red_sample(12, 3, .2, True)
    assert not s.red_sample(13, 3, .1, True)
    assert not s.red_sample(14, 3, .1, True)
    assert s.red_sample(15, 3, .1, True)
    assert s.events['stable_stop_s'] == 2
    assert s.phase == 'GREEN'


def test_red_overshoot_fails_even_without_bridge_evidence():
    s = Sequence()
    with pytest.raises(ValueError, match='crossing'):
        s.red_sample(12, -.01, 2, False)
    assert s.overshoot


class Light:
    all = []
    fail_once = False
    def __init__(self, id, state):
        self.id, self.state, self.frozen = id, state, False
    def get_state(self): return self.state
    def is_frozen(self): return self.frozen
    def freeze(self, state):
        for light in self.all: light.frozen = state
    def set_state(self, state):
        if self.fail_once:
            self.fail_once = False
            raise RuntimeError('RPC failure')
        self.state = state


@pytest.mark.parametrize('fail', [False, True])
def test_restore_after_normal_or_failed_override(fail):
    lights = [Light(1, 'Green'), Light(2, 'Red'), Light(3, 'Yellow')]
    Light.all = lights
    lights[1].fail_once = fail
    world = SimpleNamespace(get_actors=lambda: SimpleNamespace(filter=lambda _: lights))
    override = SignalOverride(world, {'2413': lights[0], '2395': lights[1]}, 'Red', 'Green')
    if fail:
        with pytest.raises(RuntimeError): override.start()
    else:
        override.start()
        assert all(a.frozen for a in lights)
        assert [a.state for a in lights[:2]] == ['Red', 'Green']
        assert override.restore() == []
    assert [a.state for a in lights] == ['Green', 'Red', 'Yellow']
    assert not any(a.frozen for a in lights)
    assert override.restore() == []


def test_live_discovery_checks_lane_and_direction(mapping):
    from project_support.carla_traffic_light_bridge import discover
    actors = []
    for i, s in enumerate(mapping['signals']):
        p = s['carla_stop_pose']
        wp = SimpleNamespace(road_id=p['road_id'], section_id=p['section_id'], lane_id=p['lane_id'],
            transform=SimpleNamespace(location=SimpleNamespace(x=p['x'], y=-p['y']),
                                      rotation=SimpleNamespace(yaw=-math.degrees(p['yaw']))))
        actors.append(SimpleNamespace(id=i, get_opendrive_id=lambda s=s: s['opendrive_id'],
                                      get_stop_waypoints=lambda wp=wp: [wp]))
    world = SimpleNamespace(get_map=lambda: SimpleNamespace(name='/Game/Carla/Maps/Town05'),
                            get_actors=lambda: SimpleNamespace(filter=lambda _: actors))
    assert set(discover(world, mapping)) == {'2413', '2395'}
    actors[0].get_stop_waypoints()[0].lane_id = 2
    with pytest.raises(ValueError, match='differs'):
        discover(world, mapping)


def test_signal_controller_waits_for_initial_actor_snapshot(mapping, monkeypatch):
    import time
    import carla
    import project_support.carla_traffic_light_test_controller as module
    events, actors = [], []
    frame = [0]
    for i, s in enumerate(mapping['signals']):
        p = s['carla_stop_pose']
        wp = SimpleNamespace(road_id=p['road_id'], section_id=p['section_id'], lane_id=p['lane_id'],
            transform=SimpleNamespace(location=SimpleNamespace(x=p['x'], y=-p['y']),
                                      rotation=SimpleNamespace(yaw=-math.degrees(p['yaw']))))
        actors.append(SimpleNamespace(id=i, get_opendrive_id=lambda s=s: s['opendrive_id'],
                                      get_stop_waypoints=lambda wp=wp: [wp]))
    def wait(_):
        events.append('existing_owner_frame')
        frame[0] = 1
    world = SimpleNamespace(get_snapshot=lambda: SimpleNamespace(frame=frame[0]),
        wait_for_tick=wait, get_map=lambda: SimpleNamespace(name='Town05'),
        get_actors=lambda: SimpleNamespace(filter=lambda _: actors if frame[0] else []))
    client = SimpleNamespace(set_timeout=lambda _: None, get_world=lambda: world)
    monkeypatch.setattr(carla, 'Client', lambda *args: client)
    monkeypatch.setattr(module, 'SignalOverride', lambda *args:
        SimpleNamespace(start=lambda: events.append('signal_override')))
    node = object.__new__(module.TestController)
    node.start_wall, node.override = time.monotonic(), None
    node.bridge_ready, node.fresh = True, lambda *args: True
    node.document, node.report = mapping, {}
    node.get_parameter = lambda key: SimpleNamespace(value=dict(timeout_s=100., host='localhost', port=2000)[key])
    node.get_logger = lambda: SimpleNamespace(info=lambda _: None)
    node.sample()
    assert events == ['existing_owner_frame', 'signal_override']
    assert set(node.report['runtime_actor_ids']) == {'2413', '2395'}


@pytest.mark.parametrize('problem', ['stale_snapshot', 'rpc_failure', 'competing_publisher'])
def test_bridge_never_restamps_stale_green(mapping, problem):
    import time
    from project_support.carla_traffic_light_bridge import TrafficLightBridge
    from builtin_interfaces.msg import Time
    bridge = object.__new__(TrafficLightBridge)
    sent = []
    bridge.document = mapping
    bridge.active_map_ok = lambda: True
    bridge.report = lambda *a, **kw: None
    bridge.world = SimpleNamespace(id=1, get_snapshot=lambda: SimpleNamespace(frame=10))
    bridge.client = SimpleNamespace(get_world=lambda: bridge.world)
    bridge.last_frame = 10
    bridge.last_frame_wall = time.monotonic()-(2 if problem == 'stale_snapshot' else 0)
    bridge.actors = {key: SimpleNamespace(get_state=lambda: 'Green') for key in ('2413', '2395')}
    if problem == 'rpc_failure':
        def rpc_failure(): raise RuntimeError('Disconnected')
        bridge.actors['2413'].get_state = rpc_failure
    bridge.get_clock = lambda: SimpleNamespace(now=lambda: SimpleNamespace(nanoseconds=1000000000, to_msg=lambda: Time(sec=1)))
    bridge.count_publishers = lambda _: 2 if problem == 'competing_publisher' else 1
    bridge.publisher = SimpleNamespace(publish=sent.append)
    bridge.tick()
    assert sent == []


def test_signal_restoration_failure_is_not_hidden():
    light = Light(1, 'Green')
    Light.all = [light]
    world = SimpleNamespace(get_actors=lambda: SimpleNamespace(filter=lambda _: [light]))
    override = SignalOverride(world, {'2413': light, '2395': light}, 'Red', 'Green')
    override.start()
    light.fail_once = True
    errors = override.restore()
    assert errors and 'state' in errors[0]
    assert override.restore() == errors


def test_setter_waits_for_next_carla_frame_but_mismatch_is_not_ignored():
    """A cached pre-setter frame used to fail LIVE startup immediately."""
    import time
    import carla
    from project_support.carla_traffic_light_test_controller import TestController
    node = object.__new__(TestController)
    node.start_wall = node.last_clock_wall = time.monotonic()
    node.override = object()
    node.last_clock = 1.
    node.get_parameter = lambda _: SimpleNamespace(value=100.)
    node.get_clock = lambda: SimpleNamespace(now=lambda: SimpleNamespace(nanoseconds=1000000000))
    node.bridge_ready = True
    node.fresh = lambda *args: True
    node.world = SimpleNamespace(id=1)
    node.client = SimpleNamespace(get_world=lambda: node.world)
    node.targets = {key: SimpleNamespace(get_state=lambda: carla.TrafficLightState.Green)
                    for key in ('2413', '2395')}
    node.sequence = Sequence()
    node.signal_change_deadline = time.monotonic()+2.
    node.sample()  # Last cached frame is GREEN while the RED setter is pending.
    node.signal_change_deadline = 0.
    with pytest.raises(RuntimeError, match='signal state mismatch'):
        node.sample()


def test_restoration_waits_for_streamed_freeze_acknowledgement():
    class AsyncLight(Light):
        def freeze(self, state):
            for light in self.all:
                light.pending_frozen = state
    lights = [AsyncLight(1, 'Green'), AsyncLight(2, 'Red')]
    Light.all = lights
    ticks = []
    def next_frame(timeout):
        ticks.append(timeout)
        for light in lights:
            light.frozen = light.pending_frozen
    world = SimpleNamespace(get_actors=lambda: SimpleNamespace(filter=lambda _: lights),
                            wait_for_tick=next_frame)
    override = SignalOverride(world, {'2413': lights[0], '2395': lights[1]}, 'Red', 'Green')
    override.start()
    next_frame(.1)
    assert all(light.is_frozen() for light in lights)
    assert override.restore() == []
    assert len(ticks) == 2
    assert not any(light.is_frozen() for light in lights)


def test_repeated_mission_ignores_previous_route_until_new_ready_route():
    import time
    import carla
    from project_support.carla_traffic_light_test_controller import TestController
    node = object.__new__(TestController)
    node.start_wall = node.last_clock_wall = time.monotonic()
    node.override = object()
    node.last_clock = 11.
    node.get_parameter = lambda _: SimpleNamespace(value=100.)
    node.get_clock = lambda: SimpleNamespace(now=lambda: SimpleNamespace(nanoseconds=11000000000))
    node.bridge_ready = True
    node.fresh = lambda *args: True
    node.world = SimpleNamespace(id=1)
    node.client = SimpleNamespace(get_world=lambda: node.world)
    node.targets = {'2413': SimpleNamespace(get_state=lambda: carla.TrafficLightState.Red),
                    '2395': SimpleNamespace(get_state=lambda: carla.TrafficLightState.Green)}
    node.sequence = Sequence()
    node.sequence.events['red_detection_time'] = 10.
    node.signal_change_deadline = 0.
    node.signals = SimpleNamespace(stamp=SimpleNamespace(sec=11, nanosec=0), traffic_light_groups=[])
    node.reg_ids = {'2413': 1, '2395': 2}
    node.red_seen = True
    node.odom = object()
    node.trajectory = SimpleNamespace(header=SimpleNamespace(stamp=SimpleNamespace(sec=11, nanosec=0)),
                                      points=[object(), object()])
    node.received = {'route': time.monotonic()-.2, 'trajectory': time.monotonic()-.1}
    node.route_received_ros = 11.
    node.startup_state = None
    node.report = {}
    node.checked_odom_sequence = 1
    node.get_logger = lambda: SimpleNamespace(info=lambda _: None)
    node.route_uuid = None
    node.route = SimpleNamespace(header=SimpleNamespace(stamp=SimpleNamespace(sec=9, nanosec=0)),
        uuid=SimpleNamespace(uuid=[0]*16), segments=[SimpleNamespace(primitives=[SimpleNamespace(id=1), SimpleNamespace(id=2)])])
    node.document = dict(signals=[dict(lanelet_id=1), dict(lanelet_id=2)])
    # Ego is still at the previous mission's finish. This must wait for the
    # manager's new reset and route, without latching the old UUID or failing.
    node.sample()
    assert node.route_uuid is None
    # A genuinely new route starting away from START must still be rejected.
    node.route.header.stamp.sec = 11
    node.ego = SimpleNamespace(get_transform=lambda: SimpleNamespace(location=SimpleNamespace(x=50., y=0.)))
    node.path = [dict(x=0., y=0.), dict(x=100., y=0.)]
    node.start_observed = False
    with pytest.raises(RuntimeError, match='begin near candidate START'):
        node.sample()
