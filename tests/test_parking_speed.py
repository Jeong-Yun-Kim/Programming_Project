"""Shared faster parking profile and unchanged supervision contracts."""
import math
from pathlib import Path
import sys

import pytest
import yaml

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT/'ros2_ws/src/project_support'))
from project_support.hybrid_astar_parking import path_metadata, Vehicle  # noqa: E402,I100
from project_support.parking_control import ParkingFollower  # noqa: E402
from project_support.parking_speed import ParkingSpeedProfile, speed_evidence  # noqa: E402
from project_support.reference_adapters import parking_reference  # noqa: E402
from project_support.reference_trajectory import FinalGoal  # noqa: E402

CONFIG = yaml.safe_load((ROOT/'configs/parking/reverse_candidate_0136.yaml').read_text())
PROFILE = ParkingSpeedProfile.from_config(CONFIG)


@pytest.mark.parametrize('direction', [1, -1])
@pytest.mark.parametrize('final', [True, False])
def test_continuous_monotonic_braking_envelope(direction, final):
    """Bound both braking magnitude and spatial continuity."""
    remaining = [i*.001 for i in range(4001)]
    speeds = [PROFILE.approach_speed(r, direction, final) for r in remaining]
    assert speeds[0] == 0
    assert max(speeds) == (1.5 if direction > 0 else 1.)
    assert all(a <= b for a, b in zip(speeds, speeds[1:]))
    assert all((b*b-a*a)/.002 <= .60+1e-8 for a, b in zip(speeds, speeds[1:]))
    if final:
        assert speeds[500] == pytest.approx(.35)
        assert speeds[1500] <= (1.5 if direction > 0 else 1.)
    else:
        assert PROFILE.approach_speed(1., direction) < (1.5 if direction > 0 else 1.)


def test_reference_retains_geometry_directions_stops_and_acceleration():
    """Retain every original body pose and all supervised stops."""
    source = ROOT/'configs/generated/validation/reverse_parking_live_20261011/stage_e/parking'
    raw = yaml.safe_load((source/'path.yaml').read_text())
    ref = parking_reference(raw['path'], trajectory_id='speed-test',
                            final_goal=FinalGoal('goal', **CONFIG['goal_pose']),
                            profile=PROFILE, dt=None)
    assert [s[0].direction for s in ref.segments] == [1, -1, 1, -1]
    assert all(-1 <= p.v_ref <= 1.5 for p in ref.points)
    assert all(p.v_ref == 0 for p in ref.points if p.is_cusp)
    assert ref.points[-1].v_ref == 0 and ref.points[-1].is_final_goal
    original = path_metadata(raw['path'])
    for sid, segment in enumerate(ref.segments):
        for p in (p for p in original['samples'] if p['segment_id'] == sid):
            assert any(math.dist((q.x, q.y), (p['x'], p['y'])) < 1e-8 and
                       abs(q.yaw-p['yaw']) < 1e-8 for q in segment)
        for a, b in zip(segment, segment[1:]):
            assert abs(abs(b.v_ref)-abs(a.v_ref))/(b.t-a.t) <= .60+1e-7
        tail = [p for p in segment if math.dist((p.x, p.y), (segment[-1].x, segment[-1].y)) <= 1.5]
        assert all(abs(b.v_ref) <= abs(a.v_ref)+1e-9 for a, b in zip(tail, tail[1:]))
    assert ref.duration < 105.05  # Old exact reference clock; NOT live duration.


@pytest.mark.parametrize('direction', [1, -1])
def test_follower_target_ramp_and_gear_gate(direction):
    """Hold zero reference through gear confirmation, then ramp."""
    f = ParkingFollower([[0, 0, 0, direction], [direction*10, 0, 0, direction]],
                        Vehicle(), 1.2, PROFILE)
    targets = []
    for step in range(100):
        command = f.command([0, 0, 0], 0., direction, step*.05)
        if command[1] == 1:
            assert f.target_signed_speed_mps == 0
        targets.append(abs(f.target_signed_speed_mps))
        assert f.target_signed_speed_mps*direction >= 0
    assert max(targets) == (1.5 if direction > 0 else 1.)
    assert all(b-a <= .03+1e-9 for a, b in zip(targets, targets[1:]))


@pytest.mark.parametrize('field,value', [
    ('forward', 1.51), ('reverse', 1.01),
    ('cusp_slowdown_distance', 1.49), ('final_slowdown_distance', 1.49),
    ('final_precision_speed', 0), ('acceleration', float('nan'))])
def test_unsafe_profile_rejected(field, value):
    """Reject caps above authorization and shortened slowdown zones."""
    from dataclasses import replace
    with pytest.raises(ValueError):
        replace(PROFILE, **{field: value})


def test_metrics_include_time_and_overshoot():
    """Measure both peak excess and sustained excess duration."""
    rows = [{'time_s': t, 'actual_gear': 1, 'segment': 0, 'phase': 'FOLLOW',
             'target_signed_speed_mps': 1.5, 'speed_mps': 1.7} for t in (0., .05, .1)]
    stats = speed_evidence(rows)
    assert stats['total_time_s'] == pytest.approx(.1)
    assert stats['segment_time_s'][0] == pytest.approx(.1)
    assert stats['forward']['peak_over_target_max_mps'] == pytest.approx(.2)
    assert stats['forward']['longest_follow_excess_over_0_10_mps_s'] == pytest.approx(.1)
