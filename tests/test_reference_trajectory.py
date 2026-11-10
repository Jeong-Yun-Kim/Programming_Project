"""Reference contract checks independent of controllers and live simulation."""
from dataclasses import replace
import hashlib
import json
import math
from pathlib import Path
import sys
from types import SimpleNamespace as NS

import pytest
import yaml

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / 'ros2_ws/src/project_support'))
from project_support.hybrid_astar_parking import path_metadata, wrap  # noqa: E402,I100
from project_support.reference_adapters import (  # noqa: E402
    parking_reference, ParkingSpeedProfile, road_reference)
from project_support.reference_trajectory import (  # noqa: E402
    calculate_curvature, FinalGoal, ProjectionContext, ReferencePoint, ReferenceTrajectory)

ACCEPTED = ROOT / 'configs/generated/validation/reverse_parking_live_20261011/stage_e/parking'


def point(t=0., x=0., y=0., yaw=0., v=1., direction=1, sid=0, **flags):
    return ReferencePoint(t, x, y, yaw, v, 0., direction, sid, v == 0, **flags)


def duration(t):
    sec = math.floor(t)
    return NS(sec=sec, nanosec=round((t - sec) * 1e9))


def road_message(values, times=None, frame='map'):
    points = []
    for i, (x, y, yaw, v) in enumerate(values):
        pose = NS(position=NS(x=x, y=y, z=0.),
                  orientation=NS(x=0., y=0., z=math.sin(yaw / 2), w=math.cos(yaw / 2)))
        points.append(NS(pose=pose,
                         longitudinal_velocity_mps=v, acceleration_mps2=0., heading_rate_rps=0.,
                         time_from_start=duration(times[i] if times else 0.)))
    return NS(header=NS(frame_id=frame, stamp=duration(10.25)), points=points)


@pytest.fixture(scope='module')
def accepted():
    raw = yaml.safe_load((ACCEPTED / 'path.yaml').read_text())
    config = yaml.safe_load((ROOT / 'configs/parking/reverse_candidate_0136.yaml').read_text())
    goal = FinalGoal('reverse_candidate_0136', **config['goal_pose'])
    reference = parking_reference(raw['path'], trajectory_id='accepted-E',
                                  final_goal=goal, dt=None)
    return raw, reference


@pytest.mark.parametrize('direction', [1, -1])
def test_straight_curvature_and_signed_speed(direction):
    points = [point(i, direction * i, v=direction, direction=direction) for i in range(4)]
    assert calculate_curvature(points) == pytest.approx([0.] * 4)
    assert all(p.direction * p.v_ref > 0 for p in points)


@pytest.mark.parametrize('direction', [1, -1])
@pytest.mark.parametrize('turn', [1, -1])
def test_curve_curvature_body_heading_convention(direction, turn):
    radius = 8.
    points = []
    for i in range(21):
        theta = direction * turn * i * .03
        points.append(point(i, turn * radius * math.sin(theta),
                            turn * radius * (1 - math.cos(theta)), theta, direction, direction))
    assert calculate_curvature(points) == pytest.approx([turn / radius] * 21, rel=.001)


def test_yaw_wrap_and_nearly_coincident_geometry():
    points = [point(0, 0, yaw=math.pi - .1), point(1, 1, yaw=-math.pi + .1),
              point(2, 1 + 1e-10, yaw=-math.pi + .1), point(3, 2, yaw=-math.pi + .3)]
    assert calculate_curvature(points) == pytest.approx([.2] * 4)
    ref = ReferenceTrajectory('wrap', 'test', 'map', points)
    assert abs(abs(ref.sample(.5, segment_id=0).yaw) - math.pi) < 1e-9


def test_curvature_never_looks_across_cusp():
    points = [point(0, 0), point(1, 1), point(2, 100, yaw=2., v=-1, direction=-1, sid=1),
              point(3, 99, yaw=2., v=-1, direction=-1, sid=1)]
    assert calculate_curvature(points) == pytest.approx([0.] * 4)


@pytest.mark.parametrize('changes', [
    {'v_ref': -1}, {'direction': 0}, {'t': -1}, {'segment_id': .5},
    {'yaw': math.nan}, {'curvature': math.inf},
    {'is_cusp': True}, {'is_final_goal': True}, {'is_stop': True}])
def test_invalid_sample_contract_rejected(changes):
    with pytest.raises(ValueError):
        replace(point(), **changes)


def test_nonmonotonic_time_and_unbound_final_rejected():
    with pytest.raises(ValueError, match='increasing'):
        ReferenceTrajectory('x', 'test', 'map', [point(), point()])
    with pytest.raises(ValueError, match='explicit valid final'):
        ReferenceTrajectory('x', 'test', 'map', [point(v=0, is_final_goal=True)])


def test_in_place_yaw_change_rejected():
    with pytest.raises(ValueError, match='rotate'):
        calculate_curvature([point(), point(1, yaw=.5)])


def test_road_local_stop_endpoint_never_becomes_final():
    ref = road_reference(road_message([(0, 0, 0, 1), (1, 0, 0, 1), (2, 0, 0, 0)]))
    assert ref.frame_id == 'map' and ref.stamp == 10.25
    assert ref.timing == 'speed_integral'
    assert [p.t for p in ref.points] == [0., 1., 3.]
    assert ref.points[-1].is_stop
    assert not ref.final_goal_valid and not any(p.is_final_goal for p in ref.points)
    projection = ref.project(.2, 0., frame_id='map')
    assert ref.remaining_to_goal(projection) is None
    assert not ref.goal_in_horizon(projection, .1, 200)
    assert all(p.segment_id == 0 and not p.is_cusp and p.curvature == 0 for p in ref.points)


@pytest.mark.parametrize('residue', [3e-15, -3e-15, 0.])
@pytest.mark.parametrize('direction', [1, -1])
def test_road_numerical_stop_has_bounded_timing_and_preserves_source(residue, direction):
    msg = road_message([(0, 0, .3, direction), (direction, 0, .3, residue),
                        (direction * 1.01, 0, .3, 0)])
    before = repr(msg)
    ref = road_reference(msg)
    assert repr(msg) == before
    assert ref.duration == pytest.approx(2.)
    assert all(math.isfinite(p.t) and p.t <= 2. for p in ref.points)
    assert len(ref.points) == 2 and ref.truncated_at_stop
    assert ref.points[-1].v_ref == 0 and ref.points[-1].is_stop
    assert all(p.direction == direction and p.yaw == pytest.approx(.3) for p in ref.points)
    assert not any(p.is_final_goal for p in ref.points)


@pytest.mark.parametrize('speed', [3e-15, -3e-15, 0.])
def test_road_all_numerical_stops_inherit_explicit_direction(speed):
    msg = road_message([(0, 0, .3, speed), (1, 0, .3, speed)])
    ref = road_reference(msg, stopped_direction=-1)
    assert ref.duration == 0 and len(ref.points) == 1
    assert ref.points[0].v_ref == 0 and ref.points[0].direction == -1
    assert ref.points[0].is_stop and not ref.points[0].is_final_goal


@pytest.mark.parametrize('speed', [.01, -.01, 1e-6, -1e-6])
def test_road_real_low_signed_speed_is_unchanged(speed):
    msg = road_message([(0, 0, .3, speed), (math.copysign(1., speed), 0, .3, speed)])
    ref = road_reference(msg)
    assert [p.v_ref for p in ref.points] == [speed, speed]
    assert ref.duration == pytest.approx(1. / abs(speed))
    assert not any(p.is_stop for p in ref.points)


def test_road_roundoff_threshold_is_fixed_and_has_a_sharp_boundary():
    tolerance = 64 * math.ulp(1.)
    for sign in (1, -1):
        for value, stopped in ((tolerance, True), (math.nextafter(tolerance, math.inf), False)):
            msg = road_message([(0, 0, 0, sign * 100.), (1, 0, 0, sign * value)])
            ref = road_reference(msg)
            assert ref.points[-1].is_stop == stopped
            assert ref.points[-1].v_ref == (0. if stopped else sign * value)


def test_road_roundoff_preserves_native_timing_and_local_goal_semantics():
    msg = road_message([(0, 0, 0, 1.), (1, 0, 0, -3e-15), (2, 0, 0, 0.)],
                       times=[5., 6., 7.])
    ref = road_reference(msg, final_goal=FinalGoal('parking', 1, 0, 0))
    assert [p.t for p in ref.points] == [0., 1.]
    assert ref.time_origin_offset == 5. and ref.timing == 'message_time_from_start'
    assert ref.points[-1].is_stop and not ref.points[-1].is_final_goal


@pytest.mark.parametrize('speed', [math.nan, math.inf, -math.inf])
def test_road_roundoff_does_not_mask_nonfinite_velocity(speed):
    with pytest.raises(ValueError, match='finite'):
        road_reference(road_message([(0, 0, 0, speed), (1, 0, 0, 0.)]))


@pytest.mark.parametrize('goal', [
    FinalGoal('external', 2, 0, 0), FinalGoal('external', 2, 0, 0, valid=False)])
def test_even_matching_external_road_goal_is_not_bound_by_geometry(goal):
    ref = road_reference(road_message([(0, 0, 0, 1), (2, 0, 0, 0)]), final_goal=goal)
    assert ref.final_goal == goal and ref.goal_id == 'external'
    assert not ref.points[-1].is_final_goal
    projection = ref.project(2, 0, frame_id='map')
    assert ref.remaining_to_goal(projection) is None
    assert not ref.goal_in_horizon(projection, .1, 20)


def test_road_preserves_real_message_fields_and_native_times():
    pytest.importorskip('autoware_planning_msgs')
    from autoware_planning_msgs.msg import Trajectory, TrajectoryPoint
    msg = Trajectory()
    msg.header.frame_id, msg.header.stamp.sec = 'map', 20
    for i, v in enumerate((1., 1., 0.)):
        p = TrajectoryPoint()
        p.pose.position.x = float(i)
        p.pose.orientation.w = 1.
        p.longitudinal_velocity_mps = v
        p.acceleration_mps2 = -.2
        p.time_from_start.sec = i + 5
        msg.points.append(p)
    ref = road_reference(msg)
    assert ref.timing == 'message_time_from_start' and ref.stamp == 20
    assert ref.time_origin_offset == 5.
    assert [p.t for p in ref.points] == [0., 1., 2.]
    assert ref.sample(.5, segment_id=0).x == pytest.approx(.5)
    assert all(p.direction == 1 and not p.is_final_goal for p in ref.points)


def test_road_curvature_and_fixed_dt():
    ref = road_reference(road_message([(5 * math.sin(t), 5 * (1 - math.cos(t)), t, 1.)
                                      for t in (0, .05, .1, .15, .2)]))
    assert [p.curvature for p in ref.points] == pytest.approx([.2] * 5, rel=.001)
    sampled = ref.resample(.1)
    assert all(b.t - a.t == pytest.approx(.1) for a, b in zip(sampled.points, sampled.points[1:]))
    hit = ref.project(0, 0, frame_id='map')
    assert [p.t for p in ref.sample_horizon(hit, .1, 5)] == pytest.approx([0, .1, .2, .3, .4])
    with pytest.raises(ValueError, match='moving local endpoint'):
        ref.sample_horizon(hit, .1, 20)


@pytest.mark.parametrize('speeds', [(1, 0, 0, 1), (0, 0, 0, 0), (0, 1, 0, 1)])
def test_road_never_crawls_through_stop_tail(speeds):
    ref = road_reference(road_message([(i, 0, 0, v) for i, v in enumerate(speeds)]))
    assert ref.truncated_at_stop
    assert ref.source_point_count == 4
    end = ref.points[-1]
    assert end.is_stop and not end.is_final_goal
    future = ref.sample(end.t + 100, segment_id=0)
    assert (future.x, future.v_ref) == (end.x, 0.)


def test_road_start_index_explicitly_excludes_behind_ego_stop():
    msg = road_message([(0, 0, 0, 0), (1, 0, 0, 0), (2, 0, 0, 1), (3, 0, 0, 0)])
    assert len(road_reference(msg).points) == 1
    ref = road_reference(msg, start_index=2)
    assert [p.x for p in ref.points] == [2, 3]


def test_road_reverse_zeros_use_direction_without_yaw_flip():
    ref = road_reference(road_message([(0, 0, .3, -1), (-1, 0, .3, 0)]))
    assert all(p.direction == -1 and p.yaw == pytest.approx(.3) for p in ref.points)
    stopped = road_reference(road_message([(0, 0, .3, 0)]), stopped_direction=-1)
    assert stopped.points[0].direction == -1


@pytest.mark.parametrize('bad', ['mixed_sign', 'frame', 'quaternion', 'nan', 'timing', 'empty'])
def test_invalid_road_inputs_fail_closed(bad):
    msg = road_message([(0, 0, 0, 1), (1, 0, 0, 1)])
    if bad == 'mixed_sign':
        msg.points[-1].longitudinal_velocity_mps = -1
    elif bad == 'frame':
        msg.header.frame_id = 'odom'
    elif bad == 'quaternion':
        msg.points[0].pose.orientation.w = 0
    elif bad == 'nan':
        msg.points[0].pose.position.x = math.nan
    elif bad == 'timing':
        msg.points[0].time_from_start.sec = 4
    else:
        msg.points = []
    with pytest.raises(ValueError):
        road_reference(msg)


def test_road_duplicate_points_and_identity():
    msg = road_message([(0, 0, 0, 1), (0, 0, 0, 1), (1, 0, 0, 0)])
    ref = road_reference(msg)
    assert len(ref.points) == 2
    assert ref.trajectory_id == road_reference(msg).trajectory_id
    msg.points[-1].pose.position.x = 2
    assert ref.trajectory_id != road_reference(msg).trajectory_id


def test_source_stamp_and_receipt_freshness():
    ref = road_reference(road_message([(0, 0, 0, 0)]))
    assert ref.is_fresh(10.5, 2., receipt_age=.2)
    assert not ref.is_fresh(13., 2., receipt_age=.2)
    assert not ref.is_fresh(10.5, 2., receipt_age=2.)
    assert not ref.is_fresh(1., 2., receipt_age=0.)  # clock reset/future source


def test_accepted_frfr_metadata_body_yaw_and_final_goal(accepted):
    raw, ref = accepted
    assert raw['directions'] == [1, -1, 1, -1]
    assert [segment[0].direction for segment in ref.segments] == raw['directions']
    assert len(raw['cusps']) == 3
    assert sum(p.is_cusp for p in ref.points) == 6
    for segment, original in zip(ref.segments, path_metadata(raw['path'])['segments']):
        assert segment[0].is_stop and segment[-1].is_stop
        assert segment[0].v_ref == segment[-1].v_ref == 0
        assert all(p.direction * p.v_ref > 0 for p in segment[1:-1])
        for p, xyz in ((segment[0], original['start_pose']), (segment[-1], original['end_pose'])):
            assert [p.x, p.y, p.yaw] == pytest.approx(xyz)
    # Every original geometric sample is retained with the original body yaw.
    for p in raw['path']:
        matches = [q for q in ref.points if math.hypot(q.x - p[0], q.y - p[1]) < 1e-7]
        assert matches and any(abs(wrap(q.yaw - p[2])) < 1e-9 for q in matches)
    assert sum(p.is_final_goal for p in ref.points) == 1 and ref.points[-1].is_final_goal
    assert min(p.v_ref for p in ref.points) == -.55
    assert max(p.v_ref for p in ref.points) == .85
    assert all(b.t > a.t for a, b in zip(ref.points, ref.points[1:]))


def test_profile_is_deterministic_and_acceleration_bounded(accepted):
    raw, ref = accepted
    again = parking_reference(raw['path'], trajectory_id=ref.trajectory_id,
                              final_goal=ref.final_goal, dt=None)
    assert ref == again
    for segment in ref.segments:
        for a, b in zip(segment, segment[1:]):
            assert abs(abs(b.v_ref) - abs(a.v_ref)) / (b.t - a.t) <= .3 + 1e-8


@pytest.mark.parametrize('dt', [.05, .1, .2])
def test_fixed_time_parking_resample_keeps_stopped_cusps(accepted, dt):
    _, exact = accepted
    ref = exact.resample(dt)
    assert [s[0].direction for s in ref.segments] == [1, -1, 1, -1]
    assert all(b.t - a.t == pytest.approx(dt) for a, b in zip(ref.points, ref.points[1:]))
    assert ref.duration >= exact.duration
    for a, b in zip(ref.segments, ref.segments[1:]):
        assert a[-1].is_cusp and b[0].is_cusp and a[-1].is_stop and b[0].is_stop
        assert (a[-1].x, a[-1].y, a[-1].yaw) == pytest.approx((b[0].x, b[0].y, b[0].yaw))
    assert sum(p.is_final_goal for p in ref.points) == 1
    assert abs(ref.length - exact.length) < .02


def test_short_two_point_parking_gets_motion_profile():
    ref = parking_reference([[0, 0, 0, -1], [-.01, 0, 0, -1]], trajectory_id='tiny',
                            final_goal=FinalGoal('tiny', -.01, 0, 0), dt=None)
    assert len(ref.points) == 3 and ref.points[1].v_ref < 0
    assert ref.duration > 0
    halfway = ref.sample(ref.duration / 2, segment_id=0)
    assert halfway.x == pytest.approx(-.005)


def test_wrong_parking_goal_and_speedup_rejected(accepted):
    raw, ref = accepted
    with pytest.raises(ValueError, match='final goal'):
        parking_reference(raw['path'], trajectory_id='wrong',
                          final_goal=replace(ref.final_goal, yaw=math.pi))
    with pytest.raises(ValueError, match='cruise'):
        ParkingSpeedProfile(forward=1.2)


@pytest.mark.parametrize('direction', [1, -1])
def test_forward_reverse_projection_distance_and_horizon(direction):
    ref = road_reference(road_message([(0, 0, 0, direction), (direction * 10, 0, 0, 0)]))
    hit = ref.project(direction * 4, .2, frame_id='map')
    assert hit.s == pytest.approx(4) and hit.remaining_segment_distance == pytest.approx(6)
    assert hit.cross_track_distance == pytest.approx(.2)
    p = ref.sample(hit.t, segment_id=0)
    assert p.x == pytest.approx(direction * 4)
    assert ref.sample_horizon(hit, .1, 20)[0].x == pytest.approx(p.x)


def test_crossing_progress_window_prevents_same_segment_jump():
    # Two passes through (0,0) separated by 20m of route in the SAME segment.
    values = [(-5, 0, 0, 1), (0, 0, 0, 1), (5, 0, 0, 1),
              (5, 5, 0, 1), (0, 5, 0, 1), (0, 0, 0, 1), (0, -5, 0, 0)]
    ref = road_reference(road_message(values))
    for s in (4.9, 24.9):
        hit = ref.project(0, 0, frame_id='map', context=ProjectionContext(ref.trajectory_id, 0, s),
                          search_ahead=1., search_behind=.1)
        assert hit.s == pytest.approx(round(s))


def test_same_coordinate_and_cusp_cannot_switch_segment(accepted):
    _, ref = accepted
    for sid in range(3):
        a, b = ref.segments[sid][-1], ref.segments[sid + 1][0]
        old = ref.project(a.x, a.y, frame_id='map', segment_id=sid)
        again = ref.project(b.x, b.y, frame_id='map', context=old.context)
        assert again.segment_id == sid and again.remaining_segment_distance == pytest.approx(0.)
        horizon = ref.sample_horizon(again, .1, 100)
        assert all(p.segment_id == sid and p.v_ref == 0 for p in horizon)
        assert not ref.goal_in_horizon(again, .1, 10000)
        new = ref.project(b.x, b.y, frame_id='map', segment_id=sid + 1)
        assert new.segment_id == sid + 1 and new.s == pytest.approx(old.s)
        with pytest.raises(ValueError, match='reset context'):
            ref.project(b.x, b.y, frame_id='map', segment_id=sid + 1, context=old.context)


def test_projection_never_falls_back_to_global_nearest(accepted):
    _, ref = accepted
    start = ref.points[0]
    hit = ref.project(start.x, start.y, frame_id='map', segment_id=0)
    end = ref.points[-1]
    with pytest.raises(ValueError, match='corridor'):
        ref.project(end.x, end.y, frame_id='map', context=hit.context)
    with pytest.raises(ValueError, match='Active segment'):
        ref.project(start.x, start.y, frame_id='map')
    with pytest.raises(ValueError, match='frame'):
        ref.project(start.x, start.y, frame_id='base_link', segment_id=0)
    with pytest.raises(ValueError, match='Stale'):
        ref.resample(.1).sample_horizon(hit, .1, 20)


def test_sg_follows_all_frfr_segments_and_goal_horizon_requires_final_segment(accepted):
    raw, ref = accepted
    start = ref.points[0]
    hit = ref.project(start.x, start.y, frame_id='map', segment_id=0)
    assert ref.remaining_to_goal(hit) == pytest.approx(sum(s['length_m'] for s in raw['segments']))
    direct = math.hypot(start.x - ref.final_goal.x, start.y - ref.final_goal.y)
    assert ref.remaining_to_goal(hit) > direct + 20
    assert not ref.goal_in_horizon(hit, .1, 100000)
    near = ref.sample(ref.duration - .8, segment_id=3)
    hit = ref.project(near.x, near.y, frame_id='map', segment_id=3)
    assert ref.goal_in_horizon(hit, .1, 20)
    assert not ref.goal_in_horizon(hit, .1, 5)
    horizon = ref.sample_horizon(hit, .1, 20)
    assert all(p.segment_id == 3 for p in horizon)
    assert any(p.is_final_goal for p in horizon)


@pytest.mark.parametrize('dt,count', [(0, 20), (-.1, 20), (math.nan, 20), (.1, 0), (.1, 2.5)])
def test_invalid_sampling_arguments(dt, count, accepted):
    _, ref = accepted
    p = ref.points[0]
    hit = ref.project(p.x, p.y, frame_id='map', segment_id=0)
    with pytest.raises(ValueError, match='Sampling'):
        ref.sample_horizon(hit, dt, count)


def test_coarse_resampling_rejects_erased_motion():
    ref = parking_reference([[0, 0, 0, 1], [.01, 0, 0, 1]], trajectory_id='tiny',
                            final_goal=FinalGoal('tiny', .01, 0, 0), dt=None)
    with pytest.raises(ValueError, match='resolve segment motion'):
        ref.resample(10.)


def test_all_stopped_direction_and_goal_changes_invalidate_road_identity():
    msg = road_message([(0, 0, 0, 0)])
    a = road_reference(msg, stopped_direction=1)
    b = road_reference(msg, stopped_direction=-1)
    assert a.trajectory_id != b.trajectory_id
    a = road_reference(msg, final_goal=FinalGoal('same-id', 1, 0, 0))
    b = road_reference(msg, final_goal=FinalGoal('same-id', 2, 0, 0))
    assert a.trajectory_id != b.trajectory_id


def test_validation_artifacts_are_new_and_source_evidence_unchanged(tmp_path):
    sys.path.insert(0, str(ROOT / 'scripts'))
    from validate_reference_trajectory import validate
    source = ACCEPTED / 'path.yaml'
    before = hashlib.sha256(source.read_bytes()).hexdigest()
    outputs = []
    for _ in range(2):
        out, summary = validate(source, ROOT / 'configs/parking/reverse_candidate_0136.yaml',
                                .1, tmp_path)
        outputs.append(out)
        assert summary['directions'] == [1, -1, 1, -1] and len(summary['cusps']) == 3
        assert summary['reference_swept_collision_free'] and summary['source_swept_collision_free']
        assert not summary['live_drive_performed']
        assert summary['source_collision_count'] == 0
        assert summary['number_of_points'] == len(json.loads(
            (out / 'reference_dt.json').read_text())['points'])
        assert hashlib.sha256(source.read_bytes()).hexdigest() == before
    assert outputs[0] != outputs[1]
