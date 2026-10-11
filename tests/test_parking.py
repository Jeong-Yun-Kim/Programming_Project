"""Parking geometry, direction supervision and terminal-hold regression checks."""
import math
from pathlib import Path
import sys

import pytest
import yaml

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT/'ros2_ws/src/project_support'))
from project_support.hybrid_astar_parking import CollisionMap, HybridAStar, Vehicle, split_directions
from project_support.parking_control import ParkingFollower


def test_surveyed_approach_to_goal_has_swept_clearance_and_exact_terminal():
    parking = yaml.safe_load((ROOT/'configs/generated/validation/candidate_0136_verified/validation.yaml').read_text())['candidate']['parking']
    start = [parking['approach_pose'][k] for k in ('x', 'y', 'yaw')]+[1]
    goal = [parking['goal_pose'][k] for k in ('x', 'y', 'yaw')]+[1]
    world = CollisionMap([], (-78, -45, 50, 82), Vehicle(), goal)
    path = HybridAStar(world).plan(start, goal, timeout=2.)
    assert world.path_free(path)
    assert path[-1][:3] == pytest.approx(goal[:3], abs=1e-6)
    assert all(math.dist(a[:2], b[:2]) < .2 for a, b in zip(path, path[1:]))
    # The complete body must fit; a center inside the slot is insufficient.
    assert not world.free([goal[0], goal[1]+.6, goal[2]])


def test_static_obstacle_rejects_occupied_start():
    grid = CollisionMap([(0., 0., 0., .5, .5)], (-20, 20, -20, 20), Vehicle(), (8, 0, 0))
    with pytest.raises(ValueError, match='start footprint'):
        HybridAStar(grid).plan([0, 0, 0, 1], [8, 0, 0, 1])


def test_planner_supports_reverse_and_preserves_cusp():
    grid = CollisionMap([], (-20, 20, -20, 20), Vehicle(), (0, 0, 0))
    path = HybridAStar(grid).plan([.25, 0, 0, 1], [0, 0, 0, 1])
    segments = split_directions(path)
    assert len(segments) == 1 and segments[0][-1][3] == -1
    assert segments[0][-1][:3] == pytest.approx([0, 0, 0])


def test_reverse_waits_for_stable_stop_then_gear_feedback():
    follower = ParkingFollower([[0, 0, 0, -1], [-3, 0, 0, -1]], Vehicle(), 1.2)
    for t in (0., .5, 1.):
        throttle, brake, steer, gear = follower.command([0, 0, 0], .09, 1, t)
        assert throttle == 0 and brake == 1 and gear == 1
    follower.command([0, 0, 0], 0., 1, 2.)
    follower.command([0, 0, 0], 0., 1, 2.4)
    assert follower.phase == 'SHIFT'
    command = follower.command([0, 0, 0], 0., 1, 2.5)
    assert command[0] == 0 and command[1] == 1 and command[3] == -1
    assert follower.phase == 'SHIFT'
    follower.command([0, 0, 0], 0., -1, 2.6)
    follower.command([0, 0, 0], 0., -1, 2.9)
    assert follower.phase == 'FOLLOW'
    assert follower.gear_changes[0]['speed_mps'] < .08


def test_parked_requires_speed_and_continuous_one_second_hold():
    follower = ParkingFollower([[-3, 0, 0, 1], [0, 0, 0, 1]], Vehicle(), 1.2)
    # Test terminal hold after the separately tested gear supervisor succeeds.
    follower.phase, follower.last_direction = 'FOLLOW', 1
    follower.command([-.15, 0, 0], .08, 1, 1.)
    assert not follower.done
    follower.command([-.15, 0, 0], 0., 1, 2.)
    follower.command([-.15, 0, 0], 0., 1, 2.8)
    assert not follower.done
    follower.command([-.15, 0, 0], .06, 1, 2.9)
    follower.command([-.15, 0, 0], 0., 1, 3.)
    follower.command([-.15, 0, 0], 0., 1, 4.01)
    assert follower.done


def test_reverse_overspeed_commands_brake():
    follower = ParkingFollower([[0, 0, 0, -1], [-3, 0, 0, -1]], Vehicle(), 1.2)
    follower.phase, follower.last_direction = 'FOLLOW', -1
    command = follower.command([0, 0, 0], .85, -1, 1.)
    assert command[0] == 0 and command[1] >= .6
