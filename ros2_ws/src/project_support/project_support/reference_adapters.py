"""Pure road/parking conversion; no subscriptions, controls or gear supervision."""

from bisect import bisect_left
from dataclasses import asdict
import hashlib
import json
import math

from .hybrid_astar_parking import path_metadata, wrap
from .parking_speed import ParkingSpeedProfile
from .reference_trajectory import ReferencePoint, ReferenceTrajectory, with_curvature


# m/s: 64 binary64 ULPs at a fixed 1 m/s scale cover observed ~3e-15
# stop roundoff with a small arithmetic margin. Never scale by snapshot speed:
# this is numerical zero, not a physical stop/low-speed threshold.
ROAD_VELOCITY_ROUNDOFF_MPS = 64 * math.ulp(1.0)


def parking_reference(path, *, trajectory_id, final_goal, stamp=None,
                      profile=ParkingSpeedProfile(), dt=.1):
    """
    Reuse Hybrid A* segments/cusps, then add a deterministic stop-to-stop clock.

    The explicit goal must match the accepted maneuver, not the slot inward axis.
    dt=None retains all geometry and exact speed-profile breakpoints. The default
    produces a fixed .1 s representation. Neither representation proves gear
    feedback, tracking clearance or completed parking.
    """
    metadata = path_metadata(path)
    if not metadata['segments']:
        raise ValueError('Parking path has no motion segment')
    if final_goal is None or not final_goal.valid or final_goal.target_speed != 0:
        raise ValueError('Parking requires an explicit valid stopped final goal')
    if final_goal.frame_id != 'map':
        raise ValueError('Parking geometry is in ROS map frame')
    points = []
    for desc in metadata['segments']:
        sid, direction = desc['segment_id'], desc['direction']
        samples = [p for p in metadata['samples'] if p['segment_id'] == sid]
        geometry, ss = [samples[0]], [0.]
        for p in samples[1:]:
            previous = geometry[-1]
            distance = math.hypot(p['x'] - previous['x'], p['y'] - previous['y'])
            if distance <= 1e-6:
                if abs(wrap(p['yaw'] - previous['yaw'])) > 1e-5:
                    raise ValueError('Coincident parking poses cannot rotate in place')
                continue
            geometry.append(p)
            ss.append(ss[-1] + distance)
        length = ss[-1]
        if length <= 1e-6:
            raise ValueError('Degenerate parking segment')
        cruise = profile.forward if direction == 1 else profile.reverse
        peak = min(cruise, math.sqrt(
            2 * length / (1 / profile.acceleration + 1 / profile.deceleration)))
        accelerate_to = peak ** 2 / (2 * profile.acceleration)
        brake_from = length - peak ** 2 / (2 * profile.deceleration)
        extra_knots = []
        final = sid == len(metadata['segments']) - 1
        if profile.distance_based:
            # Dense envelope knots preserve original geometry and bound the
            # interpolated speed clock, including the final precision region.
            extra_knots = [length*i/max(2, math.ceil(length/.05))
                           for i in range(1, max(2, math.ceil(length/.05)))]
            extra_knots += [max(0., length-profile.final_slowdown_distance),
                            max(0., length-profile.final_slowdown_distance/3)]
        knots = sorted(set(ss + [accelerate_to, brake_from] + extra_knots))
        knots = [s for i, s in enumerate(knots) if i == 0 or s - knots[i - 1] > 1e-9]
        # Preserve the exact endpoint even when a profile breakpoint is adjacent.
        knots[-1] = length
        t = points[-1].t + profile.cusp_hold if points else 0.
        previous_s, previous_v = 0., 0.
        for i, s in enumerate(knots):
            j = bisect_left(ss, s)
            if j == 0 or abs(ss[j] - s) <= 1e-9:
                x, y, yaw = (geometry[j][key] for key in ('x', 'y', 'yaw'))
            else:
                a, b = geometry[j - 1:j + 1]
                u = (s - ss[j - 1]) / (ss[j] - ss[j - 1])
                x, y = (a[key] + u * (b[key] - a[key]) for key in ('x', 'y'))
                yaw = wrap(a['yaw'] + u * wrap(b['yaw'] - a['yaw']))
            speed = min(peak, math.sqrt(2 * profile.acceleration * s),
                        profile.approach_speed(length - s, direction, final))
            at_start, at_end = i == 0, i == len(knots) - 1
            if at_start or at_end:
                speed = 0.
            if i:
                t += 2 * (s - previous_s) / (previous_v + speed)
            cusp = ((at_start and samples[0]['is_cusp'])
                    or (at_end and samples[-1]['is_cusp']))
            points.append(ReferencePoint(t, x, y, yaw, direction * speed, 0., direction, sid,
                                         speed == 0, cusp,
                                         at_end and samples[-1]['is_final_goal']))
            previous_s, previous_v = s, speed
    reference = ReferenceTrajectory(trajectory_id, 'hybrid_astar_parking', 'map',
                                    with_curvature(points), stamp, final_goal,
                                    timing='parking_speed_profile', source_point_count=len(path))
    return reference.resample(dt) if dt is not None else reference


def _seconds(stamp):
    if stamp.sec < 0 or not 0 <= stamp.nanosec < 1_000_000_000:
        raise ValueError('Invalid ROS time/duration')
    return float(stamp.sec) + float(stamp.nanosec) * 1e-9


def road_reference(message, *, trajectory_id=None, final_goal=None, start_index=0,
                   stopped_direction=1, expected_frame='map'):
    """
    Adapt autoware_planning_msgs/Trajectory without importing ROS at module load.

    A local snapshot contains one direction only. Mixed signs require a future
    explicitly supervised road maneuver adapter and are rejected here. At zero
    speed inherit that direction, or use stopped_direction for an all-stop path.

    Strictly increasing time_from_start is retained (rebased to zero). All-zero
    timing, as in this stack's geometric planning output, uses ds/mean(|v|).
    Invalid nonzero timing is rejected. The reachable prefix ends at the first
    stop after motion, or first pair of stopped points. No epsilon-speed crawl
    through a red-light/lead-vehicle stop. start_index allows the caller to select
    current progress past cached behind-ego stop tails; no global guess is made.
    Signed velocity roundoff within ROAD_VELOCITY_ROUNDOFF_MPS becomes exact
    zero before direction/timing decisions; the source message is unchanged.

    An externally supplied goal remains metadata only. This adapter NEVER binds
    it to a local endpoint, even when coordinates happen to coincide.
    """
    if message.header.frame_id != expected_frame or not expected_frame:
        raise ValueError('Road frame mismatch; transform the message first')
    if (not isinstance(start_index, int) or not 0 <= start_index < len(message.points)
            or stopped_direction not in (-1, 1)):
        raise ValueError('Road needs points, valid start_index and stopped_direction')
    stamp = _seconds(message.header.stamp)
    raw = []
    for p in message.points[start_index:]:
        q = p.pose.orientation
        if (not all(math.isfinite(v) for v in (q.x, q.y, q.z, q.w))
                or abs(sum(v * v for v in (q.x, q.y, q.z, q.w)) - 1) > 1e-3):
            raise ValueError('Road orientation must be a finite unit quaternion')
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y ** 2 + q.z ** 2))
        values = (p.pose.position.x, p.pose.position.y, yaw, p.longitudinal_velocity_mps)
        if not all(math.isfinite(v) for v in values):
            raise ValueError('Road pose/velocity must be finite')
        x, y, yaw, velocity = values
        if abs(velocity) <= ROAD_VELOCITY_ROUNDOFF_MPS:
            velocity = 0.0
        raw.append((x, y, yaw, velocity, _seconds(p.time_from_start)))
    signs = {1 if p[3] > 0 else -1 for p in raw if p[3] != 0}
    if len(signs) > 1:
        raise ValueError('Mixed road directions require explicit cusp supervision')
    direction = next(iter(signs), stopped_direction)
    native_time = len(raw) > 1 and all(b[4] > a[4] for a, b in zip(raw, raw[1:]))
    if not native_time and any(p[4] != 0 for p in raw) and len(raw) > 1:
        raise ValueError('Nonzero road timing must be strictly increasing')
    if trajectory_id is None:
        identity = (expected_frame, stamp, start_index, raw, stopped_direction,
                    asdict(final_goal) if final_goal else None)
        digest = hashlib.sha256(json.dumps(identity, allow_nan=False).encode()).hexdigest()[:20]
        trajectory_id = f'autoware:{digest}'
    points, t, truncated, moved = [], 0., False, False
    for i, (x, y, yaw, v, source_t) in enumerate(raw):
        if i:
            previous = points[-1]
            ds = math.hypot(x - previous.x, y - previous.y)
            if previous.v_ref == 0 and (moved or v == 0):
                truncated = True
                break
            if ds <= 1e-6:
                if abs(wrap(yaw - previous.yaw)) > 1e-5:
                    raise ValueError('Coincident road poses cannot rotate in place')
                if v != previous.v_ref:
                    raise ValueError('Coincident road points have conflicting velocities')
                if not native_time:
                    continue
            if native_time:
                t = source_t - raw[0][4]
            else:
                t += 2 * ds / (abs(previous.v_ref) + abs(v))
        points.append(ReferencePoint(t, x, y, yaw, v, 0., direction, 0, v == 0))
        moved |= v != 0
    return ReferenceTrajectory(trajectory_id, 'autoware_planning', expected_frame,
                               with_curvature(points), stamp, final_goal,
                               timing=('message_time_from_start' if native_time
                                       else 'speed_integral'),
                               speed_interpolation=not native_time,
                               source_point_count=len(message.points), truncated_at_stop=truncated,
                               time_origin_offset=raw[0][4])
