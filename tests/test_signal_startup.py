"""Exercise the real signal controller with deterministic receipt and ROS clocks."""
import copy
from pathlib import Path
import sys
from types import SimpleNamespace as NS

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]/'ros2_ws/src/project_support'))


def header(seconds):
    return NS(stamp=NS(sec=int(seconds), nanosec=round((seconds-int(seconds))*1e9)))


@pytest.fixture
def controller(monkeypatch):
    import carla
    from builtin_interfaces.msg import Time
    from project_support.carla_traffic_light_bridge import make_message
    import project_support.carla_traffic_light_test_controller as module

    clock = dict(wall=100., ros=12.)
    monkeypatch.setattr(module.time, 'monotonic', lambda: clock['wall'])
    node = object.__new__(module.TestController)
    node.start_wall = node.last_clock_wall = 100.
    node.last_clock = 12.
    node.get_clock = lambda: NS(now=lambda: NS(nanoseconds=round(clock['ros']*1e9)))
    node.get_parameter = lambda name: NS(value={'timeout_s': 420., 'role_name': 'ego_vehicle'}[name])
    node.logs, node.rows = [], []
    node.get_logger = lambda: NS(info=node.logs.append)
    node.save = lambda: None
    node.writer = NS(writerow=node.rows.append)
    node.report, node.done = {}, False
    node.override, node.bridge_ready = object(), True
    node.world = NS(id=1)
    node.client = NS(get_world=lambda: node.world)
    node.targets = {'2413': NS(get_state=lambda: carla.TrafficLightState.Red),
                    '2395': NS(get_state=lambda: carla.TrafficLightState.Green)}
    node.sequence = module.Sequence()
    node.sequence.events['red_detection_time'] = 10.
    node.signal_change_deadline, node.last_log = 0., 100.
    node.reg_ids = {'2413': 1, '2395': 2}
    node.signals = make_message([dict(opendrive_id=k, publish_id=v) for k, v in node.reg_ids.items()],
                               {'2413': 'Red', '2395': 'Green'}, Time(sec=12))
    node.red_seen, node.green_seen = True, False
    node.stop_seen = node.clear_seen = node.crossed_main = node.crossed_second = False
    node.route_uuid, node.startup_state = None, None
    node.route_received_ros = 11.2
    node.route = NS(header=header(11.), uuid=NS(uuid=[1]*16),
                    segments=[NS(primitives=[NS(id=1), NS(id=2)])])
    node.document = dict(signals=[dict(lanelet_id=1), dict(lanelet_id=2)])
    node.odom = None
    node.arm_odom_sequence = None
    node.odom_writer = node.timer_writer = NS(writerow=lambda row: None)
    node.receive_odom(NS(header=header(12.)))
    node.trajectory = NS(header=header(12.), points=[
        NS(pose=NS(position=NS(x=x, y=0.)), longitudinal_velocity_mps=1.) for x in (0., 100.)])
    node.received = dict(route=99., trajectory=99.5, odom=100., signals=100., bridge=100.)
    node.ego = NS(get_transform=lambda: NS(location=NS(x=0., y=0.), rotation=NS(yaw=0.)),
                  get_velocity=lambda: NS(x=0., y=0., z=0.),
                  bounding_box=NS(get_world_vertices=lambda _: [NS(x=0., y=0.)]))
    node.path = [dict(x=0., y=0.), dict(x=100., y=0.)]
    node.stop_s = {'2413': 50., '2395': 90.}
    node.goal = dict(x=100., y=0., yaw=0.)
    node.start_observed, node.goal_since = False, None
    return node, clock


@pytest.mark.parametrize('route_stamp', [None, 9., 11.])
def test_prearm_old_stale_trajectory_waits(controller, route_stamp):
    node, _ = controller
    if route_stamp is None:
        node.route = None
    else:
        node.route.header = header(route_stamp)
    node.trajectory.header = header(8.)
    node.received['trajectory'] = 95.
    node.tick()
    assert not node.done, node.report
    assert node.route_uuid is None
    assert node.rows == []


@pytest.mark.parametrize('problem', ['missing_trajectory', 'missing_odom', 'stale_odom',
    'receipt_before_route', 'receipt_equal_route', 'old_stamp_delivered_late',
    'stamp_before_route_receipt', 'stale_ros_stamp', 'future_ros_stamp', 'empty_trajectory', 'missing_lane'])
def test_prearm_requires_current_fresh_pair(controller, problem):
    node, _ = controller
    if problem.startswith('missing_') and problem != 'missing_lane':
        setattr(node, problem.removeprefix('missing_'), None)
    elif problem == 'stale_odom':
        node.odom = node.odom._replace(callback_monotonic=98.)
    elif problem == 'receipt_before_route':
        node.received['trajectory'] = 98.5
    elif problem == 'receipt_equal_route':
        node.received['trajectory'] = node.received['route']
    elif problem == 'old_stamp_delivered_late':
        node.trajectory.header = header(10.9)
    elif problem == 'stamp_before_route_receipt':
        node.trajectory.header = header(11.1)
    elif problem == 'stale_ros_stamp':
        node.route.header = node.trajectory.header = header(10.)
        node.route_received_ros = 10.
    elif problem == 'future_ros_stamp':
        node.trajectory.header = header(13.)
    elif problem == 'empty_trajectory':
        node.trajectory.points = []
    else:
        node.route.segments[0].primitives.pop()
    node.tick()
    assert not node.done, node.report
    assert node.route_uuid is None


def test_new_pair_arms_and_records_timing_once(controller):
    node, _ = controller
    node.tick()
    assert not node.done, node.report
    assert node.route_uuid == '01'*16
    assert len(node.rows) == 1
    arm = node.report['route_arm']
    assert arm['route_stamp_s'] == 11.
    assert arm['trajectory_stamp_s'] == 12.
    assert arm['route_received_wall_s'] == 99.
    assert arm['trajectory_received_wall_s'] == 99.5
    node.tick()
    assert sum('SIGNAL_ROUTE_ARMED' in log for log in node.logs) == 1


@pytest.mark.parametrize('problem,reason', [
    ('trajectory_stale', 'Trajectory stream stale'), ('odom_stale', 'Odometry stream stale'),
    ('trajectory_missing', 'Trajectory stream stale'), ('odom_missing', 'Odometry stream stale'),
    ('route_missing', 'Route missing'), ('route_changed', 'Route UUID changed'),
    ('bridge_lost', 'Bridge readiness lost'), ('bridge_stale', 'Bridge readiness lost'),
    ('lane_missing', 'both mapped signal lanes')])
def test_postarm_errors_fail(controller, problem, reason):
    node, _ = controller
    node.tick()
    assert node.route_uuid == '01'*16
    if problem == 'odom_stale':
        node.odom = node.odom._replace(callback_monotonic=95.)
    elif problem in ('trajectory_stale', 'bridge_stale'):
        node.received[problem.split('_')[0]] = 95.
    elif problem.endswith('_missing') and problem != 'lane_missing':
        setattr(node, problem.split('_')[0], None)
    elif problem == 'route_changed':
        node.route.uuid.uuid = [2]*16
    elif problem == 'bridge_lost':
        node.bridge_ready = False
    else:
        node.route.segments[0].primitives.pop()
    node.tick()
    assert node.done and node.report['status'] == 'FAILED'
    assert reason in node.report['reason']


@pytest.mark.parametrize('failure', ['old_header', 'callback_gap', 'frozen_header', 'regression'])
def test_recent_callback_cannot_conceal_a_stale_source(controller, failure):
    node, clock = controller
    node.tick()
    assert node.route_uuid
    if failure == 'old_header':
        # A freshly dispatched, in-order message with an already expired stamp.
        clock.update(wall=100.1, ros=13.2)
        node.receive_odom(NS(header=header(12.2)))
    elif failure == 'callback_gap':
        clock.update(wall=101., ros=13.)
        node.receive_odom(NS(header=header(13.)))
    elif failure == 'regression':
        clock.update(wall=100.1, ros=12.1)
        node.receive_odom(NS(header=header(11.99)))
    else:
        for i in range(1, 12):
            clock['wall'] = 100. + i*.1
            node.receive_odom(NS(header=header(12.)))
    assert not node.fresh('odom')


def test_callback_advances_during_delay_and_sim_clock_rewind_still_fails(controller):
    node, clock = controller
    node.tick()
    for i in range(1, 25):
        clock.update(wall=100.+i*.05, ros=12.+i*.05)
        node.receive_odom(NS(header=header(clock['ros'])))
    assert node.fresh('odom')
    clock['ros'] = 11.
    node.tick()
    assert node.done and node.report['reason'] == 'Simulation clock moved backwards'


def test_wait_diagnostics_do_not_repeat_and_timeout_still_fails(controller):
    node, clock = controller
    node.route.header = header(9.)
    for _ in range(40):
        node.tick()
    assert not node.done
    assert sum('WAITING_FOR_NEW_ROUTE' in log for log in node.logs) == 1
    clock['wall'] += 421.
    node.tick()
    assert node.report['status'] == 'FAILED'
    assert 'timed out' in node.report['reason']


def test_route_replacement_while_waiting_requires_another_new_trajectory(controller):
    node, _ = controller
    node.trajectory.header = header(10.9)
    node.tick()
    assert node.route_uuid is None
    node.route = copy.deepcopy(node.route)
    node.route.uuid.uuid = [2]*16
    node.route.header = header(12.)
    node.received['route'] = 99.9
    node.trajectory.header = header(11.5)
    node.tick()
    assert node.route_uuid is None
    node.receive('trajectory', NS(header=header(12.), points=node.trajectory.points))
    node.tick()
    assert not node.done, node.report
    assert node.route_uuid == '02'*16
