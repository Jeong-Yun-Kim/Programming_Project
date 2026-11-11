"""Read-only input gates and reference association, without ROS dependencies."""

from bisect import bisect_left
import math

from .reference import reference_horizon
from ..reference_adapters import road_reference
from ..traffic_signal_mapping import project as project_polyline


def input_gate(phase, state, reference, now, wall, settings):
    """Separate monotonic receipt age from ROS header age, including at a stop."""
    if phase != 'ROAD_DRIVING':
        return 'NMPC_SHADOW_ROAD_INACTIVE'
    for key, value, maximum in (
        ('STATE', state, settings['state_max_age_s']),
        ('REFERENCE', reference, settings['reference_max_age_s']),
    ):
        if value is None:
            return 'WAITING_FOR_' + key
        if value.get('invalid'):
            return value['invalid'] if isinstance(value['invalid'], str) else 'INVALID_' + key
        age, receipt = now - value['stamp'], wall - value['receipt']
        if (
            not all(math.isfinite(v) for v in (age, receipt))
            or not -settings['future_tolerance_s'] <= age <= maximum
            or not 0 <= receipt <= maximum
        ):
            return 'STALE_' + key
    return None


def source_start_index(message, state, anchor=None):
    """
    Associate a new road snapshot, rejecting ambiguous/localization jumps.

    Reuse the existing polyline projection, with heading and previous body-pose
    association. This runs only on snapshot receipt; subsequent cycles retain
    the ReferenceTrajectory's bounded ProjectionContext.
    """
    if not message.points:
        raise ValueError('Empty road snapshot')
    geometry = []
    for p in message.points:
        q = p.pose.orientation
        values = (p.pose.position.x, p.pose.position.y, q.x, q.y, q.z, q.w)
        if not all(math.isfinite(v) for v in values):
            raise ValueError('Nonfinite road geometry')
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y**2 + q.z**2))
        geometry.append({'x': p.pose.position.x, 'y': p.pose.position.y, 'yaw': yaw})
    # Association is local in physical space, but never jumps between disjoint
    # repeated passes through a crossing. A discontinuity requires explicit reset.
    candidates = []
    for i, p in enumerate(geometry):
        dyaw = math.atan2(math.sin(p['yaw'] - state[2]), math.cos(p['yaw'] - state[2]))
        if (
            math.hypot(p['x'] - state[0], p['y'] - state[1]) <= 5.0
            and abs(dyaw) <= math.pi / 3
            and (anchor is None or math.hypot(p['x'] - anchor[0], p['y'] - anchor[1]) <= 7.0)
        ):
            candidates.append(i)
    if not candidates:
        raise ValueError('No continuous heading-compatible road association')
    if any(b != a + 1 for a, b in zip(candidates, candidates[1:])):
        raise ValueError('Ambiguous road snapshot association at repeated geometry')
    lo, hi = candidates[0], candidates[-1]
    if lo == hi:
        return lo
    subset = geometry[lo: hi + 1]
    lengths = [0.0]
    for a, b in zip(subset, subset[1:]):
        lengths.append(lengths[-1] + math.hypot(b['x'] - a['x'], b['y'] - a['y']))
    if lengths[-1] < 1e-9:
        return lo
    hit = project_polyline({'x': state[0], 'y': state[1]}, subset)
    right = bisect_left(lengths, hit['s_m'])
    index = (
        right
        if right == 0 or lengths[right] - hit['s_m'] < hit['s_m'] - lengths[right - 1]
        else right - 1
    )
    return lo + index


class RoadReferenceTracker:
    """Retain projection progress within each immutable planning snapshot."""

    def __init__(self):
        self.reset()

    def reset(self):
        self.message = None
        self.reference = None
        self.context = None
        self.projection = None
        self.anchor = None

    def horizon(self, message, state, config):
        if message is not self.message:
            start = source_start_index(message, state, self.anchor)
            reference = road_reference(message, start_index=start)
            self.reference, self.message, self.context = reference, message, None
        hit = self.reference.project(state[0], state[1], frame_id='map', context=self.context)
        horizon = reference_horizon(self.reference, hit, config)
        self.context = hit.context
        self.projection = hit
        self.anchor = (horizon.points[0].x, horizon.points[0].y)
        return horizon
