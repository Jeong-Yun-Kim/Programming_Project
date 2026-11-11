"""Explicit actual FinalGoal objective input, separate from reference terminal."""

from dataclasses import dataclass
import math


@dataclass(frozen=True)
class GoalPrecision:
    """A gated cost at the first prediction node clamped to the real final goal."""

    goal: object
    trajectory_id: str
    segment_id: int
    node: int
    beta: float
    position_weight: float = 16.0
    yaw_weight: float = 12.0
    velocity_weight: float = 8.0

    def parameters(self, horizon, count):
        """Reject stale/misbound goals; beta=0 removes the term exactly."""
        values = (self.beta, self.position_weight, self.yaw_weight, self.velocity_weight)
        if not all(math.isfinite(v) and v >= 0 for v in values) or self.beta > 1:
            raise ValueError('Invalid actual-goal weights')
        if self.beta == 0:
            return [0.0] * (count + 7)
        g = self.goal
        if (
            g is None
            or not g.valid
            or g.frame_id != horizon.frame_id
            or self.trajectory_id != horizon.trajectory_id
            or self.segment_id != horizon.segment_id
            or type(self.node) is not int
            or not 0 <= self.node < count
        ):
            raise ValueError('Actual goal identity/node mismatch')
        if any(p.is_final_goal for p in horizon.points[: self.node]) and not (
            self.node == 1 and horizon.points[0].is_final_goal
        ):
            raise ValueError('Actual goal node must be its first clamped sample')
        for p in horizon.points[self.node:]:
            if (
                not p.is_final_goal
                or not p.is_stop
                or p.is_cusp
                or math.hypot(p.x - g.x, p.y - g.y) > 1e-6
                or abs(math.atan2(math.sin(p.yaw - g.yaw), math.cos(p.yaw - g.yaw))) > 1e-6
                or p.v_ref != g.target_speed
            ):
                raise ValueError('Actual goal is not the bound stopped horizon endpoint')
        mask = [self.beta if i == self.node else 0.0 for i in range(count)]
        return [
            g.x,
            g.y,
            g.yaw,
            g.target_speed,
            self.position_weight,
            self.yaw_weight,
            self.velocity_weight,
            *mask,
        ]
