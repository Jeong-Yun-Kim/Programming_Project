"""Exercise goal validation and stale-route barriers using installed ROS messages."""
from pathlib import Path
import sys
from types import SimpleNamespace

import pytest

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / 'ros2_ws/src/project_support'))
pytest.importorskip('rclpy')
pytest.importorskip('autoware_adapi_v1_msgs')
from autoware_planning_msgs.msg import LaneletRoute, Trajectory, TrajectoryPoint
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Odometry
from project_support.baseline_manager import BaselineManager, pose_message


def manager_without_transport():
    manager = object.__new__(BaselineManager)
    manager.old_route_uuid = bytes([1]*16)
    manager.route = LaneletRoute()
    manager.route.uuid.uuid = [2]*16
    manager.goal = dict(x=30., y=0., z=0., yaw=0.)
    manager.route.goal_pose = pose_message(manager.goal)
    manager.route_accepted_ros = 10.
    manager.odom = Odometry()
    manager.trajectory = Trajectory()
    manager.trajectory.header.stamp.sec = 11
    for x in (0., 1.):
        point = TrajectoryPoint()
        point.pose = pose_message(dict(x=x, y=0., z=0., yaw=0.))
        point.longitudinal_velocity_mps = 1.
        manager.trajectory.points.append(point)
    manager.get_logger = lambda: SimpleNamespace(error=lambda message: None, info=lambda message: None)
    manager.pending_goal = None
    manager.completion_target = None
    return manager


def test_new_route_and_fresh_moving_trajectory_required():
    manager = manager_without_transport()
    assert manager.trajectory_ready()
    manager.route.uuid.uuid = [1]*16
    assert not manager.trajectory_ready()
    manager.route.uuid.uuid = [2]*16
    manager.trajectory.header.stamp.sec = 10
    assert not manager.trajectory_ready()
    manager.trajectory.header.stamp.sec = 11
    manager.route.goal_pose.position.x = 1000.
    assert not manager.trajectory_ready()
    manager.route.goal_pose.position.x = 30.
    for point in manager.trajectory.points:
        point.longitudinal_velocity_mps = 0.
    assert not manager.trajectory_ready()


def test_invalid_rviz_frame_quaternion_and_nan_do_not_replace_goal():
    manager = manager_without_transport()
    msg = PoseStamped()
    msg.pose = pose_message(manager.goal)
    msg.header.frame_id = 'odom'
    manager.on_goal(msg)
    assert manager.pending_goal is None
    msg.header.frame_id = 'map'
    msg.pose.orientation.w = 0.
    manager.on_goal(msg)
    assert manager.pending_goal is None
    msg.pose = pose_message(manager.goal)
    msg.pose.position.x = float('nan')
    manager.on_goal(msg)
    assert manager.pending_goal is None
    msg.pose = pose_message(manager.goal)
    manager.on_goal(msg)
    assert manager.pending_goal == manager.goal


def test_completion_uses_terminal_stop_and_is_frozen_for_the_run():
    manager = manager_without_transport()
    requested = dict(manager.goal)
    # The accepted goal and planner yaw may differ from the requested pose.
    manager.route.goal_pose = pose_message(dict(x=30.5, y=0., z=0., yaw=0.1))
    for x in (30.4, 30.5, 31.):
        point = TrajectoryPoint()
        point.pose = pose_message(dict(x=x, y=0., z=0., yaw=0.08))
        point.longitudinal_velocity_mps = 0.005
        manager.trajectory.points.append(point)
    assert manager.trajectory_ready()
    target = dict(manager.completion_target)
    assert target['source'] == 'trajectory_terminal_stop'
    assert target['x'] == 30.4
    assert target['yaw'] == pytest.approx(0.08)
    manager.trajectory.points[-3].pose.position.x = 31.5
    assert manager.trajectory_ready()
    assert manager.completion_target == target
    assert manager.goal == requested


def test_cropped_trajectory_uses_accepted_route_goal_not_a_temporary_stop():
    manager = manager_without_transport()
    manager.route.goal_pose = pose_message(dict(x=30.5, y=0., z=0., yaw=0.1))
    point = TrajectoryPoint()
    point.pose = pose_message(dict(x=2., y=0., z=0., yaw=0.))
    manager.trajectory.points.append(point)
    assert manager.trajectory_ready()
    assert manager.completion_target == dict(
        x=30.5, y=0., z=0., yaw=pytest.approx(0.1), source='accepted_route_goal')
