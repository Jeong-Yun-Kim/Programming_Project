"""Shared parking speed configuration and distance envelope (no control ownership)."""
from dataclasses import dataclass
import math


@dataclass(frozen=True)
class ParkingSpeedProfile:
    """Validated profile; explicit maneuver configuration enables faster motion."""

    # Legacy callers retain the accepted original limits.
    forward: float = .85
    reverse: float = .55
    acceleration: float = .3
    deceleration: float = .3
    cusp_hold: float = .5
    cusp_slowdown_distance: float = 0.
    final_slowdown_distance: float = 0.
    final_precision_speed: float = 0.

    def __post_init__(self):
        """Reject nonfinite, excessive or underspecified profiles."""
        if not all(math.isfinite(v) and v > 0 for v in (
                self.forward, self.reverse, self.acceleration, self.deceleration, self.cusp_hold)):
            raise ValueError('Parking profile values must be finite and positive')
        extra = (self.cusp_slowdown_distance, self.final_slowdown_distance,
                 self.final_precision_speed)
        if not all(math.isfinite(v) and v >= 0 for v in extra):
            raise ValueError('Invalid slowdown values')
        if any(extra) and (self.cusp_slowdown_distance < 1.5
                           or self.final_slowdown_distance < 1.5
                           or not 0 < self.final_precision_speed <= min(
                               self.forward, self.reverse)):
            raise ValueError('Slowdown requires >=1.5 m and positive precision below cruise')
        limits = (1.50, 1.00) if self.distance_based else (.85, .55)
        if self.forward > limits[0] or self.reverse > limits[1]:
            raise ValueError('Profile exceeds verified follower cruise speeds')

    @property
    def distance_based(self):
        """Whether the explicit distance envelope is enabled."""
        return self.cusp_slowdown_distance > 0

    @classmethod
    def from_config(cls, config):
        """Read the explicit maneuver profile; absent config preserves legacy use."""
        if not config or 'parking_speed' not in config:
            return cls()
        names = {'forward_max_mps': 'forward', 'reverse_max_mps': 'reverse',
                 'acceleration_mps2': 'acceleration', 'deceleration_mps2': 'deceleration',
                 'cusp_slowdown_distance_m': 'cusp_slowdown_distance',
                 'final_slowdown_distance_m': 'final_slowdown_distance',
                 'final_precision_speed_mps': 'final_precision_speed'}
        values = config['parking_speed']
        if set(values) != set(names):
            raise ValueError('parking_speed must specify exactly the supported profile fields')
        return cls(**{names[k]: float(v) for k, v in values.items()})

    def approach_speed(self, remaining, direction, final=False):
        """
        Unsigned continuous distance envelope shared by reference and follower.

        Squared speed is piecewise linear in distance, so each braking portion
        respects deceleration. Forward braking starts at 1.875 m for 1.5/.6.
        The last third of the final slowdown zone is the precision region.
        """
        cruise = self.forward if direction > 0 else self.reverse
        remaining = max(0., remaining)
        braking = 2 * self.deceleration * remaining
        if not self.distance_based:
            return min(cruise, math.sqrt(braking))
        if final:
            precision_distance = self.final_slowdown_distance / 3
            transition = max(self.final_slowdown_distance - precision_distance,
                             (cruise**2 - self.final_precision_speed**2) / (2*self.deceleration))
            cap = self.final_precision_speed**2 + (cruise**2-self.final_precision_speed**2) * max(
                0., remaining-precision_distance) / transition
        else:
            slowdown = max(self.cusp_slowdown_distance, cruise**2/(2*self.deceleration))
            cap = cruise**2 * remaining / slowdown
        return math.sqrt(min(cruise**2, braking, cap))


def speed_evidence(rows):
    """
    Measure execution time and overshoot, including deceleration transients.

    Positive excess compares actual speed against the contemporaneous target;
    braking phases are excluded from FOLLOW overshoot, but retained in maxima.
    Longest excess episode uses a .10 m/s reporting threshold, not a safety gate.
    """
    if not rows:
        return {}
    result = {'total_time_s': rows[-1]['time_s']-rows[0]['time_s'], 'segment_time_s': {}}
    for a, b in zip(rows, rows[1:]):
        sid = a['segment']
        result['segment_time_s'][sid] = (result['segment_time_s'].get(sid, 0.)
                                         + b['time_s']-a['time_s'])
    for label, direction in (('forward', 1), ('reverse', -1)):
        selected = [r for r in rows if r['actual_gear']*direction > 0]
        target = max((abs(r['target_signed_speed_mps']) for r in selected), default=0.)
        actual = max((r['speed_mps'] for r in selected), default=0.)
        excess, longest, episode = 0., 0., 0.
        for a, b in zip(rows, rows[1:]):
            valid = (a['phase'] == 'FOLLOW' and a['actual_gear']*direction > 0
                     and a['target_signed_speed_mps']*direction > 0)
            delta = a['speed_mps']-abs(a['target_signed_speed_mps']) if valid else 0.
            excess = max(excess, delta)
            episode = episode+b['time_s']-a['time_s'] if delta > .10 else 0.
            longest = max(longest, episode)
        result[label] = {'target_max_mps': target, 'actual_max_mps': actual,
                         'peak_over_target_max_mps': max(0., actual-target),
                         'follow_max_instantaneous_excess_mps': excess,
                         'longest_follow_excess_over_0_10_mps_s': longest}
    return result
