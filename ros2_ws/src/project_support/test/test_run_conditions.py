"""Check measured run boundaries without a simulator or DDS transport."""
import math
import time
from unittest.mock import Mock, patch
from types import SimpleNamespace

import pytest
from autoware_planning_msgs.msg import LaneletRoute
from autoware_vehicle_msgs.msg import SteeringReport
from nav_msgs.msg import Odometry
from std_srvs.srv import SetBool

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
    node.reset_wall = time.monotonic()
    node.steering = None
    node.steering_wall = node.last_neutral_log = 0.0
    node.neutral_since = node.neutral_sample_ros = None
    node.steering_reset_enabled = False
    node.steering_reset_future = None
    node.steering_reset_client = Mock()
    node.steering_reset_client.call_async.return_value.result.return_value = SetBool.Response(success=True)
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
    node.transition.assert_not_called()  # One neutral report is not a hold.
    for stamp in (11., 11.2, 11.4, 11.6):
        steering_sample(node, stamp)
    node.step()
    node.transition.assert_called_once_with('SETTLE')
    node.transition.reset_mock()
    node.steering.steering_tire_angle = -0.04
    node.reset_wall -= 6.0
    node.step()
    node.finish.assert_called_once_with(False, 'steering_reset_timeout')
    message = node.get_logger().error.call_args.args[0]
    assert message.startswith('Steering neutral timeout:')
    for key in ('angle=', 'report_age=', 'speed=', 'gate_engaged=', 'reset_age=',
                'report_stamp=', 'reset_ros=', 'carla_velocity='):
        assert key in message
    node.vehicle.apply_control.assert_not_called()


def test_neutral_hold_requires_both_speeds_and_disengage():
    node = manager()
    node.state = 'NEUTRAL'
    node.odom.twist.twist.linear.x = 0.0
    for stamp in (11., 11.2, 11.4, 11.6):
        steering_sample(node, stamp)
    assert node.steering_stable()
    for field, value in (('gate_engaged', True), ('odom_wall', 0.)):
        old = getattr(node, field)
        setattr(node, field, value)
        assert not node.steering_stable()
        setattr(node, field, old)
    node.vehicle.get_velocity.return_value.length.return_value = 0.2
    assert not node.steering_stable()
    node.vehicle.get_velocity.return_value.length.return_value = 0.0
    node.odom.twist.twist.linear.x = 0.2
    assert not node.steering_stable()
    node.vehicle.apply_control.assert_not_called()


def steering_sample(node, stamp, angle=0.01):
    msg = SteeringReport(steering_tire_angle=angle)
    msg.stamp.sec = int(stamp)
    msg.stamp.nanosec = round((stamp-int(stamp))*1e9)
    node.ros_time = lambda: stamp
    node.on_steering(msg)


def test_neutral_is_observed_for_half_a_second_before_routing():
    node = manager()
    node.state = 'SETTLE'
    node.mode = 'rviz'
    with patch('project_support.baseline_manager.time.monotonic', return_value=100.):
        node.state_wall = 99.4
        node.preparation_wall = node.odom_wall = node.steering_wall = 100.
        node.odom.twist.twist.linear.x = 0.0
        for stamp in (11., 11.2, 11.4):
            steering_sample(node, stamp)
        node.step()
        node.transition.assert_called_once_with('NEUTRAL')
        node.transition.reset_mock()
        steering_sample(node, 11.6)
        node.step()
        node.transition.assert_called_once_with('ROUTE')
    node.vehicle.apply_control.assert_not_called()


@pytest.mark.parametrize('bad', ['excursion', 'duplicate', 'gap', 'reversal', 'wall_gap'])
def test_every_report_must_be_continuous_and_neutral(bad):
    node = manager()
    node.state = 'NEUTRAL'
    node.odom.twist.twist.linear.x = 0.0
    for stamp in (11., 11.2, 11.4):
        steering_sample(node, stamp)
    if bad == 'excursion':
        steering_sample(node, 11.45, angle=0.031)
    elif bad == 'duplicate':
        steering_sample(node, 11.4)
    elif bad == 'gap':
        steering_sample(node, 12.0)
    elif bad == 'reversal':
        steering_sample(node, 11.3)
    else:
        node.steering_wall -= 1.
        steering_sample(node, 11.45)
    steering_sample(node, 12.1 if bad == 'gap' else 11.6)
    node.step()
    node.transition.assert_not_called()
    node.finish.assert_not_called()


def test_steering_mode_waits_for_ack_and_propagates_rejection():
    node = manager()
    future = node.steering_reset_client.call_async.return_value
    future.done.return_value = False
    assert not node.steering_reset_mode(True)
    assert node.steering_reset_client.call_async.call_args.args[0].data
    assert not node.steering_reset_mode(True)
    future.done.return_value = True
    assert node.steering_reset_mode(True)
    assert not node.steering_reset_mode(False)
    assert not node.steering_reset_client.call_async.call_args.args[0].data
    assert node.steering_reset_mode(False)
    future.result.return_value = SetBool.Response(success=False, message='not stopped')
    assert not node.steering_reset_mode(True)
    with pytest.raises(RuntimeError, match='not stopped'):
        node.steering_reset_mode(True)
    node.vehicle.apply_control.assert_not_called()


def test_engage_waits_for_release_ack_and_checks_measured_steering_again():
    node = manager()
    node.state = 'LOGGER_RECORD'
    node.completed = 1
    node.logger_ack = dict(command='record')
    node.steering_reset_enabled = True
    node.odom.twist.twist.linear.x = 0.0
    for stamp in (11., 11.2, 11.4, 11.6):
        steering_sample(node, stamp)
    future = node.steering_reset_client.call_async.return_value
    future.done.return_value = False
    node.step()
    assert not node.steering_reset_client.call_async.call_args.args[0].data
    node.step()
    node.transition.assert_not_called()
    future.done.return_value = True
    node.step()
    node.transition.assert_called_once_with('DRIVING')
    assert 'Run 2 start steering neutral: tire_angle=0.010000 rad' in (
        node.get_logger().info.call_args.args[0])
    node.transition.reset_mock()
    steering_sample(node, 11.7, angle=0.04)
    node.step()
    node.transition.assert_not_called()
    node.finish.assert_called_once_with(False, 'steering_not_neutral_before_engage')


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
    vehicle.get_velocity.return_value.length.return_value = 0.0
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
    node.reset_vehicle.assert_not_called()  # Interface must acknowledge first.
    node.step()
    node.reset_vehicle.assert_called_once()
    assert node.state == 'NEUTRAL'
