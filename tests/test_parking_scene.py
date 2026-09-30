"""Geometry and swept-body checks that cannot be replaced by centre distances."""
import copy
import math
from pathlib import Path
import sys

import pytest
import yaml

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT/'ros2_ws/src/project_support'))
from project_support.hybrid_astar_parking import Vehicle, CollisionMap, HybridAStar, rectangle_clearance, swept_path_clearance
from project_support.parking_scene import offset_pose, pose_box, apply_layout, ParkingScene, clean_scene, snapshot_ready


def test_slot_offsets_follow_rotated_local_lateral_axis():
    target = dict(x=7., y=-2., z=.2, yaw=.73)
    left, right = offset_pose(target, lateral=3.), offset_pose(target, lateral=-3.)
    assert [(left[k]+right[k])/2 for k in ('x', 'y')] == pytest.approx([7., -2.])
    delta = [left[k]-target[k] for k in ('x', 'y')]
    assert delta[0]*math.cos(target['yaw'])+delta[1]*math.sin(target['yaw']) == pytest.approx(0.)
    assert math.hypot(*delta) == pytest.approx(3.)


def test_sat_containment_crossing_touching_and_true_corner_distance():
    assert rectangle_clearance((0, 0, 0, 3, 1), (0, 0, math.pi/2, 3, 1)) == 0
    assert rectangle_clearance((0, 0, .4, 3, 2), (0, 0, -.7, .5, .5)) == 0
    assert rectangle_clearance((0, 0, 0, 1, 1), (2, 0, 0, 1, 1)) == 0
    assert rectangle_clearance((0, 0, 0, 1, 1), (3, 3, 0, 1, 1)) == pytest.approx(math.sqrt(2))


def test_swept_validation_finds_collision_between_noncolliding_endpoints():
    small = Vehicle(length=1., width=.5, bbox_offset=0.)
    obstacle = (0., 0., 0., .1, .1)
    path = [[-2, 0, 0, 1], [2, 0, 0, 1]]
    assert all(rectangle_clearance(pose_box(dict(x=p[0], y=p[1], yaw=p[2]),
                dict(length=small.length, width=small.width)), obstacle) > 0 for p in path)
    with pytest.raises(RuntimeError, match='no certified'):
        swept_path_clearance(path, small, {'car': obstacle})


def test_swept_validation_covers_rotation_not_only_translation():
    vehicle = Vehicle(length=4., width=1.)
    with pytest.raises(RuntimeError, match='no certified'):
        swept_path_clearance([[0, 0, 0], [0, 0, math.pi/2]], vehicle,
                             {'car': (1.4, 1.4, 0., .2, .2)})


def test_minimum_body_clearance_is_conservative_and_positive():
    v = Vehicle(length=4., width=2.)
    result = swept_path_clearance([[-2, 0, 0], [2, 0, 0]], v, {'left': (0, 3, 0, 2, 1)})
    assert result['sampled_clearance_m']['left'] == pytest.approx(1.)
    assert result['conservative_clearance_m']['left'] == pytest.approx(.9875)


def test_scene_is_opt_in_and_preserves_original_validation_geometry():
    path = ROOT/'configs/generated/validation/candidate_0136_verified'
    original = yaml.safe_load((path/'validation.yaml').read_text())['candidate']['parking']
    before = copy.deepcopy(original)
    layout = yaml.safe_load((path/'realistic_parking_scene.yaml').read_text())['parking_scene']
    realistic = apply_layout(original, layout)
    assert original == before
    assert realistic['approach_pose'] == original['approach_pose']
    assert realistic['required_barrier_ids'] == original['required_barrier_ids']
    assert realistic['goal_pose'] == layout['target']['pose']
    target, left, right = [layout[s]['pose'] for s in ('target', 'left', 'right')]
    assert [(left[k]+right[k])/2 for k in ('x', 'y')] == pytest.approx([target['x'], target['y']])
    assert all(layout[s]['ground_validation']['bbox_clearance_verified'] for s in ('target', 'left', 'right'))


class FakeActor:
    def __init__(self, role, identifier=1, speed=0., sensor=False):
        self.attributes = dict(role_name=role)
        self.id, self.speed, self.is_alive = identifier, speed, True
        self.type_id = 'sensor.other.collision' if sensor else 'vehicle.lincoln.mkz_2020'
        self.stopped = False

    def get_velocity(self):
        return type('Velocity', (), {'length': lambda _: self.speed})()

    def destroy(self):
        self.is_alive = False
        return True

    def stop(self):
        self.stopped = True


def test_keep_removes_sensors_and_later_cleanup_is_idempotent():
    scene = ParkingScene(None, None, {}, None)
    car, sensor = FakeActor('parking_static_left'), FakeActor('', sensor=True)
    scene.actors['left'] = car
    scene.sensors.append(sensor)
    scene.close(keep=True)
    assert sensor.stopped and not sensor.is_alive and car.is_alive
    scene.close()
    scene.close()
    assert not car.is_alive


def test_scene_clean_only_destroys_stopped_scene_roles():
    actors = [FakeActor('ego_vehicle', 1), FakeActor('parking_static_left', 2),
              FakeActor('parking_static_right', 3), FakeActor('parking_mvp_fixture', 4)]
    collection = type('Collection', (), {'filter': lambda _, pattern: actors})()
    world = type('World', (), {'get_actors': lambda _: collection})()
    actors[2].speed = .1
    with pytest.raises(RuntimeError, match='moving'):
        clean_scene(world)
    assert all(a.is_alive for a in actors)
    actors[2].speed = 0.
    assert clean_scene(world) == [2, 3, 4]
    assert actors[0].is_alive


@pytest.mark.parametrize('start_key,vehicle_key', [('approach_actual', 'vehicle'), ('handoff_actual', 'handoff_vehicle')])
def test_live_scene_replay_plans_around_actual_parked_boxes(start_key, vehicle_key):
    fixture = ROOT/'configs/generated/validation/candidate_0136_verified/parking_scene_collision_map.yaml'
    saved = yaml.safe_load(fixture.read_text())
    vehicle = Vehicle(**dict(saved[vehicle_key], margin=saved['planning_margin_m']))
    goal = [saved['goal'][k] for k in ('x', 'y', 'yaw')]
    grid = CollisionMap(saved['boxes'][:-3], saved['bounds'], vehicle, goal)
    # These are measured actor bboxes, not decoration added after planning.
    for body in saved['parked_actor_boxes'].values():
        assert body in saved['boxes']
        assert not grid.free(body[:3])
    path = HybridAStar(grid, swept=True).plan(saved[start_key], goal, timeout=60.)
    assert path[-1][:3] == pytest.approx(goal, abs=1e-6)
    result = swept_path_clearance(path, Vehicle(**saved[vehicle_key]), saved['parked_actor_boxes'], grid)
    assert min(result['conservative_clearance_m'].values()) > .5


def test_paused_world_inventory_requires_a_snapshot_before_actor_checks():
    class World:
        frame = 0
        ticks = 0

        def get_snapshot(self):
            return self

        def wait_for_tick(self, timeout):
            raise RuntimeError('paused')

        def tick(self):
            self.frame = 20
            self.ticks += 1

    world = World()
    with pytest.raises(RuntimeError, match='tick owner'):
        snapshot_ready(world)
    assert world.ticks == 0
    snapshot_ready(world, allow_bootstrap_tick=True)
    snapshot_ready(world, allow_bootstrap_tick=True)
    assert world.ticks == 1
