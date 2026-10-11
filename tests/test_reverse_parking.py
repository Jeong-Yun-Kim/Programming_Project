"""Signed reference, cusp, stop/gear and final-footprint safety regressions."""
import math
from pathlib import Path
import sys

import numpy as np
import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]/'ros2_ws/src/project_support'))
from project_support.hybrid_astar_parking import (
    CollisionMap, HybridAStar, Vehicle, path_metadata, split_directions,
    swept_path_clearance, wrap)
from project_support.parking_control import ParkingFollower, motion_evidence


def test_survey_includes_modern_carla_static_car_and_truck_labels():
    from types import SimpleNamespace as NS
    sys.path.insert(0, str(Path(__file__).resolve().parents[1]/'scripts'))
    from full_mission_parking import ParkingSurvey
    labels = NS(Any=0, Car=1, Truck=2)  # No legacy Vehicles member in 0.9.16.
    boxes = {kind: [NS(location=NS(x=x, y=-5., z=1.), rotation=NS(yaw=90.),
                      extent=NS(x=2.5, y=1., z=1.))] for kind, x in ((1, -10.), (2, -15.))}
    world = NS(get_environment_objects=lambda _: [], get_level_bbs=lambda label: boxes[label],
               get_actors=lambda: [])
    survey = ParkingSurvey(world, None, NS(CityObjectLabel=labels),
                           dict(length=4.9, width=1.84, height=1.49))
    assert [o[-1] for o in survey.obstacles] == ['Car', 'Truck']
    assert [o[0][0] for o in survey.obstacles] == [-10., -15.]


def test_live_map_excludes_only_measured_ego_from_modern_car_inventory(monkeypatch):
    from types import SimpleNamespace as NS
    sys.path.insert(0, str(Path(__file__).resolve().parents[1]/'scripts'))
    import run_parking
    vehicle = Vehicle()
    half = (vehicle.length/2, vehicle.width/2)
    obstacles = [(np.array([x, 0.]), (np.array([1., 0.]), np.array([0., 1.])),
                  half, 0., 1.5, label) for x, label in ((0., 'Car'), (0., 'actor'), (5., 'Car'))]
    monkeypatch.setattr(run_parking, 'ParkingSurvey', lambda *a, **kw: NS(obstacles=obstacles))
    ego = NS(bounding_box=NS(location=None),
             get_transform=lambda: NS(transform=lambda _: NS(x=0., y=0.)))
    parking = dict(goal_pose=dict(x=15., y=0., yaw=0.),
                   approach_pose=dict(x=0., y=0., yaw=0.), slot_dimensions_m=dict(length=5.8, width=2.8))
    grid = run_parking.collision_map(NS(get_map=lambda: None), None, ego, vehicle, parking, NS(objects=[]))
    assert len(grid.boxes) == 4  # one other car and three slot walls
    assert grid.boxes[0][:2] == (5., 0.)
    assert len(grid.static_vehicle_boxes) == 1


def follower(direction=-1):
    return ParkingFollower([[0, 0, 0, direction], [direction*3, 0, 0, direction]], Vehicle(), 1.2)


def confirm(f, old, new):
    for t in (0., .31):
        assert f.command([0, 0, 0], 0., old, t) == [0., 1., 0., old]
    assert f.phase == 'SHIFT'
    assert f.command([0, 0, 0], 0., old, .4)[3] == new
    f.command([0, 0, 0], 0., new, .5)
    assert f.phase == 'SHIFT'
    command = f.command([0, 0, 0], 0., new, .71)
    assert command[:2] == [0., 1.] and f.phase == 'FOLLOW'


@pytest.mark.parametrize('direction', [-1, 1])
@pytest.mark.parametrize('steer', [-.4, 0., .4])
def test_signed_primitive_uses_body_heading_and_reversible_sweep(direction, steer):
    grid = CollisionMap([], (-30, 30, -30, 30), Vehicle(), [20, 0, 0])
    planner = HybridAStar(grid, swept=True)
    start = [0, 0, .6, direction]
    path = planner.primitive(start, direction, steer)
    assert path and all(p[3] == direction for p in path)
    travel = planner.axle(path[-1])-planner.axle(start)
    assert direction*np.dot(travel[:2], [math.cos(.6), math.sin(.6)]) > .7
    assert wrap(path[-1][2]-.6) == pytest.approx(direction*.8*math.tan(steer)/grid.vehicle.wheelbase)
    back = planner.primitive(path[-1], -direction, steer)
    assert back[-1][:3] == pytest.approx(start[:3])
    assert planner.path_valid([start, *path, *back])


def test_segmentation_metadata_shares_cusp_without_changing_body_yaw():
    path = [[0, 0, .2, 1], [2, .4, .2, 1], [1, .2, .2, -1], [0, 0, .2, -1]]
    segments = split_directions(path)
    assert segments[0][-1][:3] == segments[1][0][:3]
    assert segments[1][0][3] == -1
    meta = path_metadata(path)
    assert meta['directions'] == [1, -1]
    assert len(meta['cusps']) == 1
    assert sum(p['is_cusp'] for p in meta['samples']) == 2
    assert all(p['is_stop'] for p in meta['samples'] if p['is_cusp'])
    assert all(p['yaw'] == .2 for p in meta['samples'])
    assert meta['samples'][-1]['is_final_goal']
    assert segments[-1][-1] == path[-1]


def test_zero_length_direction_markers_are_not_motion_segments():
    assert split_directions([[0, 0, 0, 1], [0, 0, 0, 1]]) == []
    assert path_metadata([[0, 0, 0, 1], [-1, 0, 0, -1]])['directions'] == [-1]
    with pytest.raises(ValueError, match='direction'):
        split_directions([[0, 0, 0, 0]])


def test_reverse_region_checks_full_body_and_margin_at_entrance_curb():
    from project_support.parking_maneuver import reverse_region_free
    maneuver = dict(lot_interior_max_x=-57.790018)
    assert not reverse_region_free([-59.03, 61.15, .0574], Vehicle(), maneuver)
    assert not reverse_region_free([-58.88, 61.72, .1341], Vehicle(), maneuver)
    assert reverse_region_free([-65, 60.6, 0], Vehicle(), maneuver)


def test_reverse_goal_keeps_slot_open_mouth_and_exact_terminal():
    goal = [0, 0, math.pi]
    grid = CollisionMap([], (-25, 25, -25, 25), Vehicle(), goal, slot_yaw=0.)
    old = CollisionMap([], grid.bounds, grid.vehicle, [0, 0, 0])
    assert grid.boxes == old.boxes
    path = HybridAStar(grid, swept=True).plan([-8, 0, math.pi, 1], goal, goal_direction=-1)
    assert path[-1][:3] == pytest.approx(goal)
    assert path_metadata(path)['directions'] == [-1]
    assert all(abs(abs(p[2])-math.pi) < 1e-9 for p in path)
    assert grid.in_slot(path[-1])
    assert not grid.in_slot([-2, 0, math.pi])  # free at the mouth, not parked
    clearance = swept_path_clearance(path, grid.vehicle, {'left': (0, 3, 0, 2.45, .92)}, grid)
    assert clearance['conservative_clearance_m']['left'] > 1.


def test_reverse_sweep_rejects_obstacle_between_free_samples():
    grid = CollisionMap([(0, 0, 0, .1, .1)], (-20, 20, -20, 20),
                        Vehicle(length=1., width=.5), [10, 0, 0])
    path = [[2, 0, 0, -1], [-2, 0, 0, -1]]
    assert grid.path_free(path)
    assert not HybridAStar(grid, swept=True).path_valid(path)
    with pytest.raises(RuntimeError, match='swept footprint'):
        swept_path_clearance(path, grid.vehicle, {}, grid)


@pytest.mark.parametrize('old,new', [(1, -1), (-1, 1)])
def test_both_gear_transitions_wait_for_stop_and_actual_confirmation(old, new):
    f = follower(new)
    confirm(f, old, new)
    assert f.gear_changes[0]['from_gear'] == old
    assert f.gear_changes[0]['to_gear'] == new
    assert f.gear_changes[0]['speed_mps'] < .08
    assert f.gear_changes[0]['confirmed_hold_s'] >= .2
    assert f.command([0, 0, 0], 0., new, .8)[0] > 0


def test_unstable_stop_resets_before_shift():
    f = follower()
    for t, speed in [(0., 0.), (.2, .08), (.4, 0.), (.6, 0.)]:
        assert f.command([0, 0, 0], speed, 1, t)[3] == 1
        assert f.phase == 'BRAKE'
    f.command([0, 0, 0], 0., 1, .71)
    assert f.phase == 'SHIFT'


def test_motion_during_shift_requires_new_full_stable_stop():
    f = follower()
    f.command([0, 0, 0], 0., 1, 0.)
    f.command([0, 0, 0], 0., 1, .31)
    f.command([0, 0, 0], 0., -1, .4)
    assert f.command([0, 0, 0], .09, -1, .5)[3] == -1
    assert f.phase == 'BRAKE' and f.stopped_since is None
    assert f.command([0, 0, 0], .09, -1, .55)[3] == -1
    f.command([0, 0, 0], 0., -1, .6)
    f.command([0, 0, 0], 0., -1, .8)
    assert f.phase == 'BRAKE'


def test_feedback_missing_times_out_without_throttle():
    f = follower()
    f.command([0, 0, 0], 0., 1, 0.)
    f.command([0, 0, 0], 0., 1, .31)
    for t in (.4, 1., 2., 3.3):
        assert f.command([0, 0, 0], 0., 1, t)[:2] == [0., 1.]
        assert f.phase == 'SHIFT'
    with pytest.raises(RuntimeError, match='timed out'):
        f.command([0, 0, 0], 0., 1, 3.5)


def test_feedback_flicker_cannot_start_follow():
    f = follower()
    f.command([0, 0, 0], 0., 1, 0.)
    f.command([0, 0, 0], 0., 1, .31)
    for t, gear in [(.4, -1), (.55, 1), (.6, -1), (.75, -1)]:
        assert f.command([0, 0, 0], 0., gear, t)[:2] == [0., 1.]
    assert f.phase == 'SHIFT'


def test_follow_gear_mismatch_is_failure():
    f = follower()
    confirm(f, 1, -1)
    with pytest.raises(RuntimeError, match='Gear feedback'):
        f.command([0, 0, 0], 0., 1, .8)


def test_cusp_brakes_in_old_gear_before_next_segment():
    f = ParkingFollower([[0, 0, 0, 1], [2, 0, 0, 1], [-3, 0, 0, -1]], Vehicle(), 1.2)
    confirm(f, 1, 1)
    command = f.command([1.9, 0, 0], .15, 1, .8)
    assert command[:2] == [0., 1.] and command[3] == 1
    assert f.phase == 'BRAKE' and f.segment == 1
    assert f.command([1.9, 0, 0], .1, 1, 1.)[3] == 1


def test_near_goal_cannot_bypass_stop_or_shift_supervisor():
    f = follower()
    assert f.command([-3, 0, 0], .2, 1, 0.)[3] == 1
    assert f.phase == 'BRAKE' and not f.done


@pytest.mark.parametrize('p,speed', [([-3, 0, .15], 0.), ([-2, 0, 0], 0.), ([-3, 0, 0], .06)])
def test_position_yaw_speed_must_all_pass(p, speed):
    f = follower()
    confirm(f, 1, -1)
    for t in (1., 2., 3.):
        f.command(p, speed, -1, t)
        assert not f.done


@pytest.mark.parametrize('invalid', [{'collisions': 1}, {'footprint_valid': False}])
def test_collision_or_invalid_footprint_cannot_park(invalid):
    f = follower()
    confirm(f, 1, -1)
    with pytest.raises(RuntimeError, match='collision or invalid'):
        f.command([-3, 0, 0], 0., -1, 1., **invalid)
    assert not f.done


def test_terminal_hold_requires_continuous_position_yaw_speed():
    f = follower()
    confirm(f, 1, -1)
    f.command([-3, 0, 0], 0., -1, 1.)
    f.command([-3, 0, 0], 0., -1, 1.9)
    assert not f.done
    f.command([-2.75, 0, 0], 0., -1, 2.)
    f.command([-3, 0, 0], 0., -1, 2.1)
    f.command([-3, 0, 0], 0., -1, 3.)
    assert not f.done
    f.command([-3, 0, 0], 0., -1, 3.11)
    assert f.done


def test_motion_evidence_requires_physical_displacement_and_actual_gear():
    def row(x, gear, t, phase='FOLLOW', segment=0):
        return dict(x=x, y=0., yaw=0., actual_gear=gear, time_s=t,
                    speed_mps=0., phase=phase, segment=segment, brake=1.)
    rows = [row(0, 1, 0), row(1, 1, 1), row(1, -1, 2, 'SHIFT'),
            row(1, -1, 3, segment=1), row(0, -1, 4, segment=1)]
    evidence = motion_evidence(rows)
    assert evidence['forward_distance_m'] == 1.
    assert evidence['reverse_distance_m'] == 1.
    assert evidence['segment_motion_distance_m'] == {0: 1., 1: 1.}
    assert evidence['actual_reverse_movement_observed']
    for fake in ([row(0, -1, 0), row(0, -1, 1)],
                 [row(0, -1, 0), row(1, -1, 1)],
                 [row(1, 1, 0), row(0, 1, 1)]):
        assert not motion_evidence(fake)['actual_reverse_movement_observed']


def test_straight_arc_connector_accepts_roundoff_at_zero_tangent():
    grid = CollisionMap([], (-30, 30, -30, 30), Vehicle(), [20, 20, 0])
    planner = HybridAStar(grid, swept=True)
    start = [0, 0, .005890379699037052]
    straight = planner.primitive(start, 1, 0., length=6.)
    arc = planner.primitive(straight[-1], 1, .55,
                           length=math.pi/2*grid.vehicle.wheelbase/math.tan(.55))
    tail = planner.connect(arc[-1], start, -1)
    assert tail and tail[-1][:3] == pytest.approx(start)


@pytest.mark.parametrize('start_key,vehicle_key', [('approach_actual', 'vehicle'), ('handoff_actual', 'handoff_vehicle')])
def test_realistic_reverse_maneuver_preserves_slot_and_turns_inside_lot(start_key, vehicle_key):
    import copy
    import yaml
    from project_support.parking_scene import apply_layout
    from project_support.parking_maneuver import apply_maneuver, plan_maneuver
    root = Path(__file__).resolve().parents[1]
    fixture = root/'configs/generated/validation/candidate_0136_verified'
    original = yaml.safe_load((fixture/'validation.yaml').read_text())['candidate']['parking']
    layout = yaml.safe_load((fixture/'realistic_parking_scene.yaml').read_text())['parking_scene']
    maneuver = yaml.safe_load((root/'configs/parking/reverse_candidate_0136.yaml').read_text())
    saved = yaml.safe_load((root/maneuver['collision_map_file']).read_text())
    realistic = apply_layout(original, layout)
    before = copy.deepcopy(realistic)
    parking = apply_maneuver(realistic, maneuver)
    assert realistic == before
    assert parking['slot_boundary'] == realistic['slot_boundary']
    assert parking['approach_pose'] == realistic['approach_pose']
    goal = [parking['goal_pose'][k] for k in ('x', 'y', 'yaw')]
    vehicle = Vehicle(**dict(saved[vehicle_key], margin=saved['planning_margin_m']))
    grid = CollisionMap(saved['boxes'][:-3], saved['bounds'], vehicle, goal,
                        slot_yaw=parking['slot_inward_yaw'])
    assert np.asarray(grid.boxes) == pytest.approx(np.asarray(saved['boxes']))
    planner = HybridAStar(grid, swept=True)
    path = plan_maneuver(planner, saved[start_key], parking, maneuver)
    meta = path_metadata(path)
    assert meta['directions'] == [1, -1, 1, -1] and len(meta['cusps']) == 3
    assert all(s['length_m'] > 1. for s in meta['segments'])
    # Every reverse footprint stays wholly west of the measured curb; the
    # prior road-cusp alternatives contacted it in CARLA despite a free 2D map.
    for x, y, yaw, direction in path:
        if direction == -1:
            east_corner = x+vehicle.bbox_offset*math.cos(yaw)+vehicle.length/2*abs(math.cos(yaw))+vehicle.width/2*abs(math.sin(yaw))
            assert east_corner < -57.790018-vehicle.margin
    assert path[-1][:3] == pytest.approx(goal)
    assert grid.in_slot(path[-1])
    result = swept_path_clearance(path, Vehicle(**saved[vehicle_key]),
        dict(saved['static_vehicle_boxes'], **saved['parked_actor_boxes']), grid)
    assert min(result['conservative_clearance_m'].values()) > saved['planning_margin_m']
    # Modern static Nissan/CarlaCola boxes must block the failed old maneuver.
    assert not grid.free([-74.55925750732422, 62.27745056152344, 2.8174475994074526])
    assert not grid.free([-78.71746001999031, 70.06283740312014, 1.5766867064939336])
    for field, value in [('x', goal[0]+.1), ('yaw', realistic['goal_pose']['yaw'])]:
        bad = copy.deepcopy(maneuver)
        bad['goal_pose'][field] = value
        with pytest.raises(ValueError):
            apply_maneuver(realistic, bad)
