"""
Provide an observation-only reference contract of physical body poses.

Curvature is d(body yaw)/d(signed path distance), not travel-heading curvature.
Neither time nor projection authorizes a direction change. A caller must retain
the measured stop/gear supervisor and explicitly select the active segment.
"""

from bisect import bisect_left, bisect_right
from dataclasses import dataclass, field, replace
import math

from .hybrid_astar_parking import wrap
from .traffic_signal_mapping import project as project_polyline


@dataclass(frozen=True)
class ReferencePoint:
    t: float
    x: float
    y: float
    yaw: float
    v_ref: float
    curvature: float
    direction: int
    segment_id: int
    is_stop: bool = False
    is_cusp: bool = False
    is_final_goal: bool = False

    def __post_init__(self):
        if not all(math.isfinite(v) for v in (
                self.t, self.x, self.y, self.yaw, self.v_ref, self.curvature)):
            raise ValueError('Reference values must be finite')
        if (self.t < 0 or self.direction not in (-1, 1)
                or not isinstance(self.segment_id, int) or self.segment_id < 0):
            raise ValueError('Invalid time, direction or segment_id')
        if self.direction * self.v_ref < 0:
            raise ValueError('Velocity/direction inconsistency')
        if self.is_stop != (self.v_ref == 0):
            raise ValueError('is_stop must agree with zero velocity')
        if (self.is_cusp or self.is_final_goal) and not self.is_stop:
            raise ValueError('Cusps and final goals require a stop')


@dataclass(frozen=True)
class FinalGoal:
    goal_id: str
    x: float
    y: float
    yaw: float
    target_speed: float = 0.
    valid: bool = True
    frame_id: str = 'map'

    def __post_init__(self):
        if not self.goal_id or not self.frame_id or not all(math.isfinite(v) for v in (
                self.x, self.y, self.yaw, self.target_speed)):
            raise ValueError('Final goal needs identity, frame and finite values')


@dataclass(frozen=True)
class ProjectionContext:
    trajectory_id: str
    segment_id: int
    s: float


@dataclass(frozen=True)
class Projection:
    trajectory_id: str
    nearest_index: int
    segment_id: int
    s: float
    segment_s: float
    cross_track_distance: float
    remaining_segment_distance: float
    remaining_path_distance: float
    t: float

    @property
    def context(self):
        return ProjectionContext(self.trajectory_id, self.segment_id, self.s)


def _distance(a, b):
    return math.hypot(b.x - a.x, b.y - a.y)


def calculate_curvature(points):
    """Return segment-local signed curvature, ignoring coincident pose repeats."""
    values = [0.] * len(points)
    for sid in dict.fromkeys(p.segment_id for p in points):
        indices = [i for i, p in enumerate(points) if p.segment_id == sid]
        unique, groups, lengths, yaws = [], [], [], []
        for i in indices:
            p = points[i]
            if unique and _distance(points[unique[-1]], p) <= 1e-6:
                if abs(wrap(p.yaw - points[unique[-1]].yaw)) > 1e-5:
                    raise ValueError('Coincident positions cannot rotate in place')
                groups[-1].append(i)
                continue
            lengths.append(lengths[-1] + _distance(points[unique[-1]], p) if unique else 0.)
            yaws.append(yaws[-1] + wrap(p.yaw - points[unique[-1]].yaw) if unique else p.yaw)
            unique.append(i)
            groups.append([i])
        for k, group in enumerate(groups):
            lo, hi = max(0, k - 1), min(len(unique) - 1, k + 1)
            curvature = (points[unique[k]].direction * (yaws[hi] - yaws[lo]) /
                         (lengths[hi] - lengths[lo])) if hi > lo else 0.
            for i in group:
                values[i] = curvature
    return tuple(values)


def with_curvature(points):
    return tuple(replace(p, curvature=k) for p, k in zip(points, calculate_curvature(points)))


@dataclass(frozen=True)
class ReferenceTrajectory:
    trajectory_id: str
    source: str
    frame_id: str
    points: tuple[ReferencePoint, ...]
    stamp: float | None = None
    final_goal: FinalGoal | None = None
    timing: str = 'speed_integral'
    # Native message times do not promise constant acceleration between samples.
    speed_interpolation: bool = True
    reference_point: str = 'carla_actor_origin'
    source_point_count: int = 0
    truncated_at_stop: bool = False
    time_origin_offset: float = 0.
    _s: tuple[float, ...] = field(init=False, repr=False)
    _bounds: tuple[tuple[int, int], ...] = field(init=False, repr=False)

    def __post_init__(self):
        object.__setattr__(self, 'points', tuple(self.points))
        if not self.trajectory_id or not self.source or not self.frame_id or not self.points:
            raise ValueError('Trajectory needs identity, source, frame and points')
        if self.stamp is not None and (not math.isfinite(self.stamp) or self.stamp < 0):
            raise ValueError('Invalid source stamp')
        if not math.isfinite(self.time_origin_offset) or self.time_origin_offset < 0:
            raise ValueError('Invalid source time origin offset')
        if self.points[0].t != 0 or self.points[0].segment_id != 0:
            raise ValueError('Trajectory must start at time/segment zero')
        if self.final_goal and self.final_goal.frame_id != self.frame_id:
            raise ValueError('Final goal frame mismatch')
        lengths, bounds, start = [0.], [], 0
        for i, (a, b) in enumerate(zip(self.points, self.points[1:]), 1):
            if b.t <= a.t:
                raise ValueError('Trajectory time must be strictly increasing')
            if a.segment_id != b.segment_id:
                if (b.segment_id != a.segment_id + 1 or a.direction == b.direction
                        or not (a.is_cusp and b.is_cusp) or _distance(a, b) > 1e-6
                        or abs(wrap(a.yaw - b.yaw)) > 1e-6):
                    raise ValueError('Segment transition requires shared stopped cusp poses')
                bounds.append((start, i - 1))
                start = i
            elif a.direction != b.direction:
                raise ValueError('Direction cannot change within a segment')
            lengths.append(lengths[-1] + _distance(a, b))
        bounds.append((start, len(self.points) - 1))
        flagged = [i for i, p in enumerate(self.points) if p.is_final_goal]
        if flagged:
            goal, end = self.final_goal, self.points[-1]
            if (flagged != [len(self.points) - 1] or goal is None or not goal.valid
                    or math.hypot(end.x - goal.x, end.y - goal.y) > 1e-6
                    or abs(wrap(end.yaw - goal.yaw)) > 1e-6
                    or goal.target_speed != end.v_ref):
                raise ValueError('Final sample must bind to the explicit valid final goal')
        object.__setattr__(self, '_s', tuple(lengths))
        object.__setattr__(self, '_bounds', tuple(bounds))

    @property
    def final_goal_valid(self):
        return self.final_goal is not None and self.final_goal.valid

    @property
    def goal_id(self):
        return self.final_goal.goal_id if self.final_goal else None

    @property
    def duration(self):
        return self.points[-1].t

    @property
    def length(self):
        return self._s[-1]

    @property
    def segments(self):
        return tuple(self.points[lo:hi + 1] for lo, hi in self._bounds)

    def is_fresh(self, now, max_age, *, receipt_age, max_receipt_age=1., future_tolerance=.1):
        """Use ROS time for stamp and monotonic time for caller-supplied receipt age."""
        if not all(math.isfinite(x) and x >= 0 for x in (
                now, max_age, receipt_age, max_receipt_age, future_tolerance)):
            return False
        return (self.stamp is not None and -future_tolerance <= now - self.stamp <= max_age
                and receipt_age <= max_receipt_age)

    def _segment_bounds(self, segment_id):
        if not isinstance(segment_id, int) or not 0 <= segment_id < len(self._bounds):
            raise ValueError('Unknown segment')
        return self._bounds[segment_id]

    def _fraction(self, a, b, u):
        va, vb = abs(a.v_ref), abs(b.v_ref)
        if self.speed_interpolation and va + vb > 1e-12:
            return (2 * va * u + (vb - va) * u * u) / (va + vb)
        return u

    def sample(self, t, *, segment_id):
        """
        Query absolute relative-time within one segment; never cross a cusp.

        Stopped endpoints hold indefinitely. Moving local endpoints raise rather
        than fabricate future geometry or invent an abrupt zero-speed target.
        """
        if not math.isfinite(t) or t < 0:
            raise ValueError('Sample time must be finite and nonnegative')
        lo, hi = self._segment_bounds(segment_id)
        start, end = self.points[lo], self.points[hi]
        if t <= start.t:
            return replace(start, t=t)
        if t >= end.t:
            if t > end.t + 1e-9 and not end.is_stop:
                raise ValueError('Horizon exceeds moving local endpoint')
            return replace(end, t=t)
        times = [p.t for p in self.points[lo:hi + 1]]
        i = lo + bisect_right(times, t) - 1
        a, b = self.points[i:i + 2]
        if abs(t - a.t) < 1e-10:
            return replace(a, t=t)
        u = (t - a.t) / (b.t - a.t)
        f = self._fraction(a, b, u)
        v = a.v_ref + u * (b.v_ref - a.v_ref)
        return ReferencePoint(t, a.x + f * (b.x - a.x), a.y + f * (b.y - a.y),
                              wrap(a.yaw + f * wrap(b.yaw - a.yaw)), v,
                              a.curvature + f * (b.curvature - a.curvature),
                              a.direction, a.segment_id, v == 0,
                              a.is_cusp and b.is_cusp, False)

    def resample(self, dt):
        """
        Sample at fixed global dt, rounding stopped ends/holds UP to a tick.

        Each segment retains its own profile clock. Only stationary time is
        added, never a blend across a cusp. Moving local endpoints are cropped
        to the last available tick. Keep the original for exact path distances.
        """
        _check_sampling(dt, 1)
        points = []
        for sid, (lo, hi) in enumerate(self._bounds):
            a, b = self.points[lo], self.points[hi]
            duration = b.t - a.t
            steps = (math.ceil(duration / dt - 1e-10) if b.is_stop
                     else math.floor(duration / dt + 1e-10))
            if self._s[hi] > self._s[lo] + 1e-6 and a.is_stop and b.is_stop and steps < 2:
                raise ValueError('Sampling dt cannot resolve segment motion')
            if points:
                gap = a.t - self.points[lo - 1].t
                hold = max(1, math.ceil(gap / dt - 1e-10))
                for _ in range(hold - 1):
                    points.append(replace(points[-1], t=len(points) * dt))
            for step in range(steps + 1):
                query_t = b.t if b.is_stop and step == steps else min(b.t, a.t + step * dt)
                p = self.sample(query_t, segment_id=sid)
                points.append(replace(p, t=len(points) * dt))
        return replace(self, trajectory_id=f'{self.trajectory_id}/dt={dt:.12g}',
                       points=tuple(points), timing=f'resampled({self.timing})')

    def project(self, x, y, *, frame_id, segment_id=None, context=None,
                search_ahead=5., search_behind=.25, max_distance=1.5):
        """Bound the existing polyline projection by segment and progress context."""
        if frame_id != self.frame_id:
            raise ValueError('Projection frame mismatch; transform the state first')
        if not all(math.isfinite(v) for v in (x, y, search_ahead, search_behind, max_distance)):
            raise ValueError('Projection arguments must be finite')
        if search_ahead <= 0 or search_behind < 0 or max_distance <= 0:
            raise ValueError('Invalid projection search bounds')
        if context is not None:
            if context.trajectory_id != self.trajectory_id:
                raise ValueError('Stale trajectory projection context')
            if segment_id is not None and segment_id != context.segment_id:
                raise ValueError('Explicitly reset context after supervised segment change')
            segment_id = context.segment_id
        if segment_id is None:
            if len(self._bounds) != 1:
                raise ValueError('Active segment required for multi-segment projection')
            segment_id = 0
        lo, hi = self._segment_bounds(segment_id)
        lower, upper = self._s[lo], self._s[hi]
        if context is not None:
            if not math.isfinite(context.s) or not lower <= context.s <= upper:
                raise ValueError('Progress context outside segment')
            lower = max(lower, context.s - search_behind)
            upper = min(upper, context.s + search_ahead)
        # Clip the polyline to the admissible arc-length interval, including
        # partial edges; no global nearest fallback when local tracking is lost.
        ss = [lower] + [s for s in self._s[lo:hi + 1] if lower < s < upper] + [upper]
        geometry = [self._at_s(s, segment_id)[0] for s in ss]
        if upper - lower < 1e-9:
            hit = {'s_m': 0., 'error_m': math.hypot(
                x - geometry[0]['x'], y - geometry[0]['y'])}
        else:
            hit = project_polyline({'x': x, 'y': y}, geometry)
        if hit['error_m'] > max_distance:
            raise ValueError('Projection outside bounded tracking corridor')
        s = min(upper, lower + hit['s_m'])
        _, index, t = self._at_s(s, segment_id)
        return Projection(self.trajectory_id, index, segment_id, s, s - self._s[lo],
                          hit['error_m'], self._s[hi] - s, self.length - s, t)

    def _at_s(self, s, segment_id):
        lo, hi = self._segment_bounds(segment_id)
        i = max(lo, min(hi, bisect_left(self._s, s, lo, hi + 1)))
        if i == lo or abs(self._s[i] - s) < 1e-10:
            p = self.points[i]
            return {'x': p.x, 'y': p.y}, i, p.t
        a, b = self.points[i - 1:i + 1]
        f = (s - self._s[i - 1]) / (self._s[i] - self._s[i - 1])
        # Invert the monotone distance/time law, including zero-speed starts.
        left, right = 0., 1.
        for _ in range(45):
            mid = (left + right) / 2
            if self._fraction(a, b, mid) < f:
                left = mid
            else:
                right = mid
        t = a.t + (left + right) / 2 * (b.t - a.t)
        return {'x': a.x + f * (b.x - a.x), 'y': a.y + f * (b.y - a.y)}, (
            i - 1 if f < .5 else i), t

    def _check_projection(self, projection):
        if projection.trajectory_id != self.trajectory_id:
            raise ValueError('Stale trajectory projection')
        lo, hi = self._segment_bounds(projection.segment_id)
        if not (self._s[lo] <= projection.s <= self._s[hi]
                and self.points[lo].t <= projection.t <= self.points[hi].t):
            raise ValueError('Projection outside segment')

    def sample_horizon(self, current_projection, dt, count):
        _check_sampling(dt, count)
        self._check_projection(current_projection)
        return tuple(self.sample(current_projection.t + i * dt,
                                 segment_id=current_projection.segment_id) for i in range(count))

    def remaining_to_goal(self, current_projection):
        """Planned-path s_g, or None if the actual goal is not bound to this path."""
        self._check_projection(current_projection)
        return self.length - current_projection.s if self.points[-1].is_final_goal else None

    def goal_in_horizon(self, current_projection, dt, count):
        _check_sampling(dt, count)
        self._check_projection(current_projection)
        end = self.points[-1]
        return bool(end.is_final_goal and end.segment_id == current_projection.segment_id
                    and end.t <= current_projection.t + (count - 1) * dt + 1e-9)


def _check_sampling(dt, count):
    if not math.isfinite(dt) or dt <= 0 or not isinstance(count, int) or count < 1:
        raise ValueError('Sampling needs positive dt and integer count')
