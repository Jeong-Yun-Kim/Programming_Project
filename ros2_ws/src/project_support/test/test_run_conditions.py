"""Check measured run boundaries without a simulator or DDS transport."""
import math
import time
from unittest.mock import Mock, patch
from types import SimpleNamespace

import pytest
from autoware_planning_msgs.msg import LaneletRoute
from autoware_vehicle_msgs.msg import SteeringReport
from nav_msgs.msg import Odometry

from project_support.baseline_manager import BaselineManager, pose_message


def manager():
    node = object.__new__(BaselineManager)
    node.config = dict(goal_position_tolerance_m=0.30, goal_yaw_tolerance_deg=3.0,
                       goal_speed_tolerance_mps=0.10, goal_hold_s=1.0,
                       steering_reset_tolerance_rad=0.03, steering_reset_timeout_s=5.0,
                       preparation_timeout_s=90.0, run_timeout_s=120.0, settle_s=0.0,
                       runs=2, controller_name='stock', scenario='curve_01')
    node.goal = dict(x=0., y=0., z=0., yaw=math.pi-0.01)
    node.completion_target = dict(node.goal, source='trajectory_terminal_stop')
    node.state = 'DRIVING'
    node.state_wall = node.preparation_wall = time.monotonic()
    node.goal_since = node.goal_sample_ros = None
    node.engage_ros = node.reset_ros = 10.0
    node.pending_goal = node.log_event = node.logger_ack = node.future = None
    node.gate_engaged = False
    node.route = LaneletRoute()
    node.accepted_route_uuid = bytes(node.route.uuid.uuid)
    node.finish = Mock()
    node.command_engage = Mock()
    node.vehicle = Mock()
    node.vehicle.get_velocity.return_value.length.return_value = 0.0
    node.get_logger = Mock(return_value=Mock())
    node.transition = Mock()
    sample(node, 10.0)
    return node


def sample(node, stamp, position=0.1, yaw_error=0.02, speed=-0.05):
    msg = Odometry()
    msg.header.stamp.sec = int(stamp)
    msg.header.stamp.nanosec = round((stamp-int(stamp))*1e9)
    # Cross the +/-pi boundary to exercise wrapped goal yaw error.
    msg.pose.pose = pose_message(dict(x=position, y=0., z=0., yaw=node.goal['yaw']+yaw_error))
    msg.twist.twist.linear.x = speed
    node.ros_time = lambda: stamp
    node.on_odometry(msg)


@pytest.mark.parametrize('bad', [dict(position=0.301), dict(yaw_error=math.radians(3.01)),
                                dict(speed=-0.101)])
def test_goal_excursion_requires_another_full_second(bad):
    node = manager()
    for stamp in (10.2, 10.4, 10.6, 10.8):
        sample(node, stamp)
    # An out-of-bounds sample between manager timer ticks must break the hold.
    sample(node, 10.9, **bad)
    for stamp in (11.0, 11.2, 11.4, 11.6, 11.8):
        sample(node, stamp)
        node.step()
    node.finish.assert_not_called()
    sample(node, 12.0)
    node.step()
    node.finish.assert_called_once_with(True, 'goal_reached')


def test_frozen_odometry_and_gaps_cannot_complete_goal():
    node = manager()
    node.ros_time = lambda: 11.1
    node.step()
    node.finish.assert_not_called()
    sample(node, 11.2)  # >0.5 s gap starts a new hold.
    node.step()
    node.finish.assert_not_called()
    assert node.goal_since == 11.2
    sample(node, 11.2)  # Duplicate timestamp invalidates continuity.
    assert node.goal_since is None
    sample(node, 11.0)  # Clock reversal cannot complete a hold.
    assert node.goal_since is None


def test_driving_timeout_still_fails():
    node = manager()
    node.ros_time = lambda: 131.0
    node.step()
    node.finish.assert_called_once_with(False, 'driving_timeout')


def test_neutral_requires_post_reset_feedback_and_times_out():
    node = manager()
    node.state = 'NEUTRAL'
    node.steering = SteeringReport()
    node.steering_wall = time.monotonic()
    node.ros_time = lambda: 11.0
    node.steering.stamp.sec = 10
    node.step()
    node.transition.assert_not_called()  # Neutral feedback from before reset.
    node.steering.stamp.sec = 11
    node.steering.steering_tire_angle = 0.04
    node.step()
    node.transition.assert_not_called()
    node.steering.steering_tire_angle = 0.02
    node.odom.twist.twist.linear.x = 0.0
    node.step()
    node.transition.assert_called_once_with('SETTLE')
    node.transition.reset_mock()
    node.steering.steering_tire_angle = -0.04
    node.state_wall -= 6.0
    node.step()
    node.finish.assert_called_once_with(False, 'steering_reset_timeout')


def test_neutral_control_only_while_preparing_stopped_and_disengaged():
    node = manager()
    node.state = 'NEUTRAL'
    node.odom.twist.twist.linear.x = 0.0
    node.neutral_control()
    control = node.vehicle.apply_control.call_args.args[0]
    assert control.steer == control.throttle == 0.0
    assert control.brake > 0.0
    node.vehicle.apply_control.reset_mock()
    for field, value in (('state', 'DRIVING'), ('state', 'SETTLE'),
                         ('state', 'LOGGER_RECORD'), ('gate_engaged', True), ('odom_wall', 0.)):
        old = getattr(node, field)
        setattr(node, field, value)
        node.neutral_control()
        node.vehicle.apply_control.assert_not_called()
        setattr(node, field, old)
    node.vehicle.get_velocity.return_value.length.return_value = 0.2
    node.neutral_control()
    node.vehicle.apply_control.assert_not_called()


def test_reset_control_stops_and_neutral_is_observed_for_half_a_second():
    node = manager()
    node.state = 'SETTLE'
    node.mode = 'rviz'
    node.steering = SteeringReport(steering_tire_angle=0.01)
    node.steering.stamp.sec = 11
    node.ros_time = lambda: 11.
    with patch('project_support.baseline_manager.time.monotonic', return_value=100.):
        node.state_wall = 99.6
        node.preparation_wall = node.odom_wall = node.steering_wall = 100.
        node.odom.twist.twist.linear.x = 0.0
        node.step()
        node.transition.assert_not_called()
        node.state_wall = 99.4
        node.step()
        node.transition.assert_called_once_with('ROUTE')
    node.vehicle.apply_control.assert_not_called()


def test_completion_target_does_not_replace_requested_goal():
    node = manager()
    requested = dict(node.goal)
    node.completion_target = dict(x=1., y=0., z=0., yaw=node.goal['yaw']+0.15,
                                  source='trajectory_terminal_stop')
    for stamp in (10.1, 10.3, 10.5, 10.7, 10.9, 11.1, 11.3):
        sample(node, stamp, position=1., yaw_error=0.15, speed=0.)
    node.step()
    node.finish.assert_called_once_with(True, 'goal_reached')
    assert node.goal == requested
    assert 'trajectory_terminal_stop' in node.get_logger().info.call_args.args[0]


@pytest.mark.parametrize('mode', ['scenario', 'rviz'])
def test_each_run_resets_motion_and_requires_new_steering_feedback(mode):
    node = manager()
    node.mode = mode
    node.scenario = dict(vehicle='vehicle.lincoln.mkz_2020', start_pose=node.goal)
    vehicle = Mock(type_id=node.scenario['vehicle'], attributes={'role_name': 'ego_vehicle'})
    node.world = Mock()
    node.world.get_map.return_value.name = 'Town05'
    node.world.get_actors.return_value.filter.return_value = [vehicle]
    node.odom.twist.twist.linear.x = 0.0
    for _ in range(2):
        node.steering = SteeringReport(steering_tire_angle=0.2)
        node.reset_vehicle()
        assert node.steering is None
        assert not node.steering_neutral()
    assert vehicle.set_target_velocity.call_count == 2
    assert vehicle.set_target_angular_velocity.call_count == 2
    assert vehicle.set_transform.call_count == (2 if mode == 'scenario' else 0)
    node.world.tick.assert_not_called()


@pytest.mark.parametrize('success', [True, False])
def test_success_and_timeout_cleanup_both_start_the_second_run(success):
    node = manager()
    node.mode = 'scenario'
    node.scenario = dict(start_pose=node.goal)
    node.completed = node.failures = 0
    node.done = False
    node.last_csv = None
    node.log_command = Mock()
    node.save_cleanup = Mock()
    node.transition = BaselineManager.transition.__get__(node)
    node.finish = BaselineManager.finish.__get__(node)
    node.reset_vehicle = Mock()
    reason = 'goal_reached' if success else 'driving_timeout'
    node.finish(success, reason)
    assert node.result['status'] == ('success' if success else 'failed')
    node.logger_ack = dict(command='finish', csv=None)
    node.step()
    assert node.state == 'CLEANUP_STOP'
    node.stopped_since = time.monotonic()-3.
    node.odom.twist.twist.linear.x = 0.0
    node.step()
    assert node.state == 'CLEANUP_CLEAR'
    node.future = Mock()
    node.future_wall = time.monotonic()
    node.future.done.return_value = True
    node.future.result.return_value.status = SimpleNamespace(success=True)
    node.step()
    assert node.state == 'IDLE' and node.completed == 1 and not node.done
    assert node.failures == int(not success)
    node.step()
    assert node.state == 'LOGGER_BEGIN'
    assert node.completion_target is None
    node.logger_ack = dict(command='begin')
    node.step()
    assert node.state == 'STOP'
    node.stopped_since = time.monotonic()-3.
    node.step()
    assert node.state == 'CLEAR'
    node.future = Mock()
    node.future_wall = time.monotonic()
    node.future.done.return_value = True
    node.future.result.return_value.status = SimpleNamespace(success=True)
    node.step()
    assert node.state == 'RESET'
    node.step()
    node.reset_vehicle.assert_called_once()
    assert node.state == 'NEUTRAL'
