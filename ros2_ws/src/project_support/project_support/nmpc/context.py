"""Reference-driven context and bounded weight policy, independent of ROS/solver."""

from dataclasses import asdict, dataclass, replace
import math
from pathlib import Path

import yaml

from .weights import NMPCWeights


def smoothstep(value):
    """Interpolate continuously with zero endpoint slope."""
    z = min(1.0, max(0.0, value))
    return z * z * (3.0 - 2.0 * z)


def percentile(values, percent):
    """Linear order statistic; an isolated spike cannot dominate the preview."""
    values = sorted(values)
    rank = (len(values) - 1) * percent / 100.0
    lo, hi = math.floor(rank), math.ceil(rank)
    return values[lo] + (rank - lo) * (values[hi] - values[lo])


@dataclass(frozen=True)
class ContextConfig:
    """Engineering thresholds derived from the protected successful references."""

    curvature_low: float = 0.005
    curvature_high: float = 0.065
    preview_percentile: float = 85.0
    acceleration_low: float = 0.15
    acceleration_high: float = 1.05
    reverse_base_demand: float = 0.35
    cusp_start_distance: float = 1.875
    cusp_full_distance: float = 0.30
    tau_rise: float = 0.20
    tau_fall: float = 0.80
    slew_rise: float = 3.0
    slew_fall: float = 1.5
    beta_start_distance: float = 1.50
    beta_full_distance: float = 0.50
    beta_horizon_ramp_s: float = 0.50

    def __post_init__(self):
        if not all(math.isfinite(v) and v >= 0 for v in asdict(self).values()):
            raise ValueError('Context thresholds must be finite and nonnegative')
        for low, high in (
            (self.curvature_low, self.curvature_high),
            (self.acceleration_low, self.acceleration_high),
            (self.cusp_full_distance, self.cusp_start_distance),
            (self.beta_full_distance, self.beta_start_distance),
        ):
            if high <= low:
                raise ValueError('Context threshold range must be positive')
        if (
            not 0 <= self.reverse_base_demand < 1
            or not 50 <= self.preview_percentile < 100
            or min(
                self.tau_rise,
                self.tau_fall,
                self.slew_rise,
                self.slew_fall,
                self.beta_horizon_ramp_s,
            )
            <= 0
            or self.tau_rise > self.tau_fall
        ):
            raise ValueError('Invalid context filtering or statistic')


@dataclass(frozen=True)
class ContextFeatures:
    """Only preview geometry, speed changes and explicit reference semantics."""

    preview_curvature: float
    preview_acceleration: float
    preview_delta_v: float
    direction: int
    segment_id: int
    distance_to_cusp: float | None
    is_cusp: bool
    final_goal_valid: bool
    final_segment: bool
    goal_in_horizon: bool
    distance_to_final_goal: float | None
    goal_node: int | None
    trajectory_match: bool
    goal_horizon_margin_s: float = 0.0
    clearance_demand: float | None = None


def context_features(reference, projection, horizon, config, policy):
    """Reuse the exact projected horizon; never extend it through a stop/cusp."""
    points = horizon.points
    if len(points) != config.N + 1:
        raise ValueError('Context requires the solver N+1 horizon')
    acceleration = [abs(b.v_ref - a.v_ref) / config.dt for a, b in zip(points, points[1:])]
    match = (
        reference.trajectory_id == projection.trajectory_id == horizon.trajectory_id
        and projection.segment_id == horizon.segment_id
        and all(p.segment_id == horizon.segment_id for p in points)
        and points == reference.sample_horizon(projection, config.dt, config.N + 1)
    )
    end = reference.segments[projection.segment_id][-1] if match else None
    final = bool(match and end.is_final_goal and reference.final_goal_valid)
    inside = bool(final and reference.goal_in_horizon(projection, config.dt, config.N + 1))
    node = next((i for i, p in enumerate(points) if p.is_final_goal), None) if inside else None
    # x[0] is a measured equality, so a goal already reached uses the next hold node.
    if node is not None:
        node = max(1, node)
    return ContextFeatures(
        percentile([abs(p.curvature) for p in points], policy.preview_percentile),
        percentile(acceleration, policy.preview_percentile),
        max(p.v_ref for p in points) - min(p.v_ref for p in points),
        points[0].direction,
        horizon.segment_id,
        projection.remaining_segment_distance if match and end.is_cusp else None,
        points[0].is_cusp,
        reference.final_goal_valid,
        final,
        inside,
        reference.remaining_to_goal(projection) if match else None,
        node,
        match,
        max(0.0, projection.t + config.N * config.dt - end.t) if inside else 0.0,
    )


@dataclass(frozen=True)
class ContextState:
    """Independent maneuver and final-goal precision demands with diagnostics."""

    features: ContextFeatures
    curvature_demand: float
    speed_change_demand: float
    reverse_demand: float
    cusp_demand: float
    alpha_raw: float
    alpha: float
    beta: float

    def diagnostics(self):
        out = asdict(self)
        out.update(out.pop('features'))
        out['clearance_demand'] = 'unavailable'
        return out


class ContextScheduler:
    """Fast rise, slower fall, explicit slew limits; beta gates never hold state."""

    def __init__(self, config=ContextConfig()):
        self.config = config
        self.alpha = 0.0

    def update(self, features, dt):
        if not math.isfinite(dt) or dt <= 0:
            raise ValueError('Scheduler dt must be finite and positive')
        c, f = self.config, features
        curvature = smoothstep(
            (f.preview_curvature - c.curvature_low) / (c.curvature_high - c.curvature_low)
        )
        speed = smoothstep(
            (f.preview_acceleration - c.acceleration_low)
            / (c.acceleration_high - c.acceleration_low)
        )
        reverse = c.reverse_base_demand if f.direction < 0 else 0.0
        cusp = (
            smoothstep(
                (c.cusp_start_distance - f.distance_to_cusp)
                / (c.cusp_start_distance - c.cusp_full_distance)
            )
            if f.distance_to_cusp is not None
            else 0.0
        )
        raw = max(curvature, speed, reverse, cusp)
        tau, slew = (c.tau_rise, c.slew_rise) if raw > self.alpha else (c.tau_fall, c.slew_fall)
        change = (raw - self.alpha) * (-math.expm1(-dt / tau))
        self.alpha = min(1.0, max(0.0, self.alpha + max(-slew * dt, min(slew * dt, change))))
        gate = (
            f.trajectory_match
            and f.final_goal_valid
            and f.final_segment
            and f.goal_in_horizon
            and f.goal_node is not None
            and f.distance_to_final_goal is not None
        )
        beta = (
            smoothstep(
                (c.beta_start_distance - f.distance_to_final_goal)
                / (c.beta_start_distance - c.beta_full_distance)
            )
            if gate
            else 0.0
        )
        # Slow final profiles can enter the 2 s horizon with distance ramp already
        # near one. Blend the horizon boundary continuously without holding stale beta.
        beta *= smoothstep(f.goal_horizon_margin_s / c.beta_horizon_ramp_s)
        return ContextState(f, curvature, speed, reverse, cusp, raw, self.alpha, beta)


class AdaptiveWeightProvider:
    """Continuous bounded engineering ranges; reference terminal stays fixed."""

    names = ('q_y', 'q_psi', 'q_v', 'q_a', 'r_delta', 'q_jerk', 'q_steer_rate')

    def __init__(self, low, high, goal_weights, fixed=NMPCWeights()):
        if set(low) != set(self.names) or set(high) != set(self.names):
            raise ValueError('Specify exactly the seven adaptive weights')
        if set(goal_weights) != {'position', 'yaw', 'velocity'}:
            raise ValueError('Specify all three actual-goal precision weights')
        if not all(
            math.isfinite(v) and v > 0
            for v in [*low.values(), *high.values(), *goal_weights.values()]
        ):
            raise ValueError('Weight bounds must be finite and positive')
        self.low, self.high, self.goal_weights, self.fixed = low, high, goal_weights, fixed

    def weights(self, alpha):
        if not math.isfinite(alpha) or not 0 <= alpha <= 1:
            raise ValueError('Alpha outside [0,1]')
        values = {k: (1 - alpha) * self.low[k] + alpha * self.high[k] for k in self.names}
        return replace(self.fixed, **values)

    def bounded(self, weights):
        return all(
            min(self.low[k], self.high[k]) - 1e-12
            <= getattr(weights, k)
            <= max(self.low[k], self.high[k]) + 1e-12
            for k in self.names
        )


def load_context_config(path, fixed=NMPCWeights()):
    """Load a separate policy file, leaving the verified core config unchanged."""
    data = yaml.safe_load(Path(path).read_text())
    return (
        ContextConfig(**data['context']),
        AdaptiveWeightProvider(
            data['weights_low'], data['weights_high'], data['goal_weights'], fixed
        ),
    )
