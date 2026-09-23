"""Check measured run boundaries without a simulator or DDS transport."""
import math
import time
from unittest.mock import Mock, patch

import pytest
from autoware_control_msgs.msg import Control
from autoware_planning_msgs.msg import LaneletRoute
from autoware_vehicle_msgs.msg import SteeringReport
from nav_msgs.msg import Odometry
from std_msgs.msg import Bool

from project_support.baseline_manager import BaselineManager, pose_message
from project_support.steering_reset_relay import SteeringResetRelay


def manager():
    node = object.__new__(BaselineManager)
    node.config = dict(goal_position_tolerance_m=0.30, goal_yaw_tolerance_deg=3.0,
                       goal_speed_tolerance_mps=0.10, goal_hold_s=1.0,
                       steering_reset_tolerance_rad=0.03, steering_reset_timeout_s=5.0,
                       preparation_timeout_s=90.0, run_timeout_s=120.0)
    node.goal = dict(x=0., y=0., z=0., yaw=math.pi-0.01)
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
    node.reset_pub = Mock()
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


def test_relay_is_neutral_only_while_stopped_disengaged_and_leased():
    node = object.__new__(SteeringResetRelay)
    node.pub = Mock()
    node.get_clock = Mock()
    command = Control()
    node.get_clock.return_value.now.return_value.to_msg.return_value = command.stamp
    node.engaged = False
    node.speed = 0.0
    with patch('project_support.steering_reset_relay.time.monotonic', return_value=10.0):
        node.odom_wall = 10.0
        node.on_reset(Bool(data=True))
        node.on_control(command)
        neutral = node.pub.publish.call_args.args[0]
        assert neutral.lateral.steering_tire_angle == 0.0
        assert neutral.longitudinal.velocity == 0.0
        assert neutral.longitudinal.acceleration < 0.0
        for field, value in (('engaged', True), ('speed', 0.2), ('reset_wall', 9.0)):
            old = getattr(node, field)
            setattr(node, field, value)
            node.on_control(command)
            assert node.pub.publish.call_args.args[0] is command
            setattr(node, field, old)
        node.on_reset(Bool(data=False))
        node.on_control(command)
        assert node.pub.publish.call_args.args[0] is command


@pytest.mark.parametrize('mode', ['scenario', 'rviz'])
def test_each_run_resets_motion_and_requires_new_steering_feedback(mode):
    node = manager()
    node.mode = mode
    node.scenario = dict(vehicle='vehicle.lincoln.mkz_2020', start_pose=node.goal)
    vehicle = Mock(type_id=node.scenario['vehicle'], attributes={'role_name': 'ego_vehicle'})
    node.world = Mock()
    node.world.get_map.return_value.name = 'Town05'
    node.world.get_actors.return_value.filter.return_value = [vehicle]
    node.reset_pub.get_subscription_count.return_value = 1
    for _ in range(2):
        node.steering = SteeringReport(steering_tire_angle=0.2)
        node.reset_vehicle()
        assert node.steering is None
        assert not node.steering_neutral()
        assert node.reset_pub.publish.call_args.args[0].data
    assert vehicle.set_target_velocity.call_count == 2
    assert vehicle.set_target_angular_velocity.call_count == 2
    assert vehicle.set_transform.call_count == (2 if mode == 'scenario' else 0)
