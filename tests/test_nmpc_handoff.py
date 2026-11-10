"""Main-only stationary completion, release ordering and rejected-command evidence."""

import json
from pathlib import Path
import sys
from types import SimpleNamespace as NS
from unittest.mock import Mock

import pytest


ROOT = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(ROOT / 'scripts'), str(ROOT / 'ros2_ws/src/project_support')]
from test_completion_config import configured_manager  # noqa: E402,I100
from project_support.baseline_manager import pose_message  # noqa: E402,I100


@pytest.fixture(params=['stock', 'nmpc_shadow', 'nmpc_active'])
def main_manager(request, monkeypatch, tmp_path):
    """Exercise real Main command generation and existing manager parameter resolution."""
    import main_full_mission as main
    import main_mission_speed
    import main_mission_telemetry
    import rclpy

    mode = request.param
    args = main.parse_args(['mission', '--controller-mode', mode])
    monkeypatch.setattr(main, 'new_output', lambda _: tmp_path)
    ego = NS(get_velocity=lambda: NS(length=lambda: 0.))
    world = NS(id=1, get_actor=lambda _: ego,
               get_settings=lambda: NS(fixed_delta_seconds=.05, synchronous_mode=True),
               get_map=lambda: NS(name='Town05'))
    monkeypatch.setattr(main, 'connect', lambda: (NS(get_server_version=lambda: 'test'), world))
    monkeypatch.setattr(main, 'inventory', lambda _: [{'id': 1, 'role': 'ego_vehicle'}])
    monitor = Mock(wall_step=.05, collisions=[], trajectory_stale_diagnostics=None)
    monitor.summary.return_value = {}
    monitor.get_publishers_info_by_topic.side_effect = lambda topic: [
        NS(node_name='nmpc_road_gate' if topic == '/trajectory_follower/control_cmd'
           else 'nmpc_road_controller')]
    monkeypatch.setattr(main_mission_telemetry, 'MainTelemetry', lambda *_: monitor)
    monkeypatch.setattr(main_mission_speed, 'SmootherOverride', lambda *_: Mock(report={}))
    monkeypatch.setattr(rclpy, 'init', lambda **_: None)
    monkeypatch.setattr(rclpy, 'ok', lambda: False)
    child = Mock(returncode=1)
    child.poll.return_value = 1
    launch = Mock(return_value=child)
    monkeypatch.setattr(main.subprocess, 'Popen', launch)
    # End immediately at the stubbed child, without ROS/CARLA/control side effects.
    assert main.mission(args) == 2
    command = launch.call_args.args[0]
    overrides = dict(arg.split(':=', 1) for arg in command if ':=' in arg)
    assert ('goal_speed_tolerance_mps' in overrides) == (mode == 'nmpc_active')
    assert ('goal_brake_hold' in overrides) == (mode == 'nmpc_active')
    assert 'goal_hold_s' not in overrides
    parameters = {
        'scenario': 'full_mission_01_validation',
        'scenarios_file': str(ROOT / 'configs/generated/validation/candidate_0136_verified'
                              / 'autoware_validation_scenario.yaml'),
        'controller_name': mode,
    }
    if 'goal_speed_tolerance_mps' in overrides:
        parameters['goal_speed_tolerance_mps'] = float(overrides['goal_speed_tolerance_mps'])
        parameters['goal_brake_hold'] = overrides['goal_brake_hold'] == 'true'
    node = configured_manager(parameters)
    assert node.thresholds()['speed_mps'] == (.05 if mode == 'nmpc_active' else .15)
    assert node.thresholds()['hold_s'] == 1.
    assert node.config['goal_brake_hold'] == (mode == 'nmpc_active')
    if mode == 'nmpc_active':
        node.goal_brake_client = Mock()
        future = node.goal_brake_client.call_async.return_value
        future.done.return_value = True
        future.result.return_value = NS(success=True, message='stopped')
    from autoware_planning_msgs.msg import LaneletRoute
    node.state = 'DRIVING'
    node.engage_ros = 10.
    node.route = LaneletRoute()
    node.accepted_route_uuid = bytes(node.route.uuid.uuid)
    node.completion_target = dict(node.goal, source='accepted_route_goal')
    node.finish = Mock()
    node.command_engage = Mock()
    return node, mode


def sample(node, offset, speed, *, step=True):
    """Feed actual odometry callbacks, including samples between manager timer ticks."""
    from nav_msgs.msg import Odometry
    msg = Odometry()
    msg.header.stamp.sec = 10 + offset // 10
    msg.header.stamp.nanosec = (offset % 10) * 100_000_000
    msg.pose.pose = pose_message(node.goal)
    msg.twist.twist.linear.x = speed
    node.ros_time = lambda: 10. + offset / 10
    node.on_odometry(msg)
    if step:
        node.step()


@pytest.mark.parametrize('speed', [.069, .051, .049, 0., -.069, -.051, -.049])
def test_main_release_requires_existing_hold_below_selected_threshold(main_manager, speed):
    node, mode = main_manager
    for i in range(11):
        sample(node, i, speed)
        if i < 10:
            node.finish.assert_not_called()
    allowed = mode != 'nmpc_active' or abs(speed) <= .05
    assert node.finish.called == allowed
    if allowed:
        node.finish.assert_called_once_with(True, 'goal_reached')
    if mode == 'nmpc_active':
        assert node.goal_brake_client.call_async.call_count == int(allowed)
    else:
        assert not hasattr(node, 'goal_brake_client')


def test_overspeed_sample_between_timer_ticks_resets_strict_hold(main_manager):
    node, mode = main_manager
    for i in range(9):
        sample(node, i, .049)
    sample(node, 9, .051, step=False)
    sample(node, 10, .049)
    if mode == 'nmpc_active':
        node.finish.assert_not_called()
        for i in range(11, 20):
            sample(node, i, .049)
            node.finish.assert_not_called()
        sample(node, 20, .049)
    node.finish.assert_called_once_with(True, 'goal_reached')


def test_strict_manager_completion_precedes_road_removal_and_parking(main_manager):
    node, mode = main_manager
    if mode != 'nmpc_active':
        return
    from autoware_vehicle_msgs.msg import Engage
    from project_support.nmpc_active_node import NMPCActiveNode
    events = ['road_publisher_active']
    future = node.goal_brake_client.call_async.return_value
    node.goal_brake_client.call_async.side_effect = lambda _: (
        events.append('goal_brake_hold_requested') or future)
    road = object.__new__(NMPCActiveNode)
    road.engaged = road.started = True
    road.released = False
    road.command_pub = object()
    road.stop_client = Mock()
    road.destroy_publisher = lambda _: events.append('road_publisher_removed')
    road.ownership = NS(event=lambda action, **_: events.append(action))

    def complete(*_):
        assert abs(node.odom.twist.twist.linear.x) <= .05
        assert node.goal_sample_ros - node.goal_since >= 1.
        events.append('strict_stable_stop')
        road.on_engage(Engage(engage=False))
        assert road.command_pub is None and road.released
        events.append('parking_acquisition_allowed')

    node.finish.side_effect = complete
    for i in range(11):
        sample(node, i, .049)
    assert events == ['road_publisher_active', 'goal_brake_hold_requested', 'strict_stable_stop',
                      'road_publisher_removed', 'RELEASED', 'parking_acquisition_allowed']


@pytest.mark.parametrize('speed,acceleration', [(.069, 0.), (0., -.07)])
def test_guard_captures_exact_rejected_command_and_keeps_stop_behavior(speed, acceleration):
    from autoware_control_msgs.msg import Control
    from project_support.nmpc.road_control import NMPC_TOPIC
    from project_support.nmpc_road_gate import RoadCommandGate
    import time

    gate = object.__new__(RoadCommandGate)
    gate.active, gate.failed, gate.parked, gate.engaged = True, None, False, False
    gate.phase, gate.speed, gate.owner_epoch = 'ROAD_DRIVING', speed, 3
    gate.state_time = gate.engage_time = time.monotonic()
    gate.forwarded = {'Stock': 0, 'NMPC': 4}
    gate.get_clock = lambda: NS(now=lambda: NS(nanoseconds=10_050_000_000))
    gate.count_publishers = lambda _: 1
    gate.get_logger = Mock()
    gate.stop_client = Mock()
    gate.pub = Mock()
    msg = Control()
    msg.stamp.sec = 10
    msg.longitudinal.acceleration = acceleration
    gate.command(msg, True)
    assert gate.failed == 'NONSTATIONARY_SETUP_COMMAND'
    gate.stop_client.call_async.assert_called_once()
    gate.pub.publish.assert_not_called()
    evidence = json.loads(json.dumps(gate.last_rejection))
    assert evidence['command_source'] == NMPC_TOPIC
    assert evidence['command_stamp'] == {'sec': 10, 'nanosec': 0}
    assert evidence['command_age_s'] == pytest.approx(.05)
    assert evidence['vehicle_speed_mps'] == speed
    assert evidence['controller_owner'] == 'NMPC' and evidence['phase'] == 'ROAD_DRIVING'
    assert evidence['lease_id'].endswith(':3:10.000000000')
    assert evidence['release_acquire_state']['road_publishers'] == 1
    assert evidence['command']['longitudinal']['acceleration'] == pytest.approx(acceleration)
    assert evidence['event_ros_time_s'] == pytest.approx(10.05)
    gate.command(msg, True)
    gate.pub.publish.assert_not_called()
    gate.stop_client.call_async.assert_called_once()


@pytest.mark.parametrize('service_state', ['pending', 'rejected', 'unavailable'])
def test_goal_brake_acknowledgement_required_for_release(main_manager, service_state):
    node, mode = main_manager
    if mode != 'nmpc_active':
        assert not node.config['goal_brake_hold']
        return
    future = node.goal_brake_client.call_async.return_value
    if service_state == 'pending':
        future.done.return_value = False
        for i in range(15):
            sample(node, i, 0.)
        node.finish.assert_not_called()
        node.goal_brake_client.call_async.assert_called_once()
        future.done.return_value = True
        sample(node, 15, 0.)
        node.finish.assert_called_once_with(True, 'goal_reached')
    else:
        if service_state == 'unavailable':
            node.goal_brake_client.service_is_ready.return_value = False
        else:
            future.result.return_value = NS(success=False, message='test rejection')
        with pytest.raises(RuntimeError, match='Goal brake hold'):
            sample(node, 0, 0.)
        node.finish.assert_not_called()


def test_goal_brake_is_not_requested_with_stale_goal_header(main_manager):
    node, mode = main_manager
    sample(node, 0, 0., step=False)
    node.ros_time = lambda: 11.
    node.step()
    node.finish.assert_not_called()
    if mode == 'nmpc_active':
        node.goal_brake_client.call_async.assert_not_called()
