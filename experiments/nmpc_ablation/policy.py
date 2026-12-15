"""Factorial switches at the native solver input, shared by actual and shadow."""

from dataclasses import asdict
import math

from project_support.nmpc.context_runtime import ContextRuntime


def selected(mode, provider, state, scheduled, goal):
    if mode not in ("F", "A", "B", "AB"):
        raise ValueError(f"Unknown study mode {mode!r}")
    alpha = state.alpha if mode in ("A", "AB") else 0.5
    weights = scheduled if mode in ("A", "AB") else provider.fixed
    return alpha, weights, goal if mode in ("B", "AB") else None


def goal_cost(term, states):
    if term is None:
        return 0.0
    x, y, yaw, speed = states[term.node]
    g = term.goal
    heading = math.atan2(math.sin(yaw - g.yaw), math.cos(yaw - g.yaw))
    return float(
        term.beta
        * (
            term.position_weight * ((x - g.x) ** 2 + (y - g.y) ** 2)
            + term.yaw_weight * heading**2
            + term.velocity_weight * (speed - g.target_speed) ** 2
        )
    )


class StudyContext(ContextRuntime):
    """Native scheduler, geometry, bounds and goal gate precede factor selection."""

    def __init__(self, root, folder, solver, weight_mode, adaptive_shadow, study_mode):
        super().__init__(root, folder, solver, weight_mode, adaptive_shadow)
        self.study_mode = study_mode

    def prepare(self, *args, **kwargs):
        super().prepare(*args, **kwargs)
        state, scheduled, goal, horizon = self.pending
        alpha, weights, term = selected(
            self.study_mode, self.provider, state, scheduled, goal
        )
        actual = self.mode == "adaptive"
        actual_weights = weights if actual else self.provider.fixed
        self.diagnostic.update(
            study_arm=self.study_mode,
            study_actual_arm=self.study_mode if actual else "F",
            actual_alpha=alpha if actual else 0.5,
            actual_beta=term.beta if actual and term else 0.0,
            candidate_alpha=alpha,
            candidate_beta=term.beta if term else 0.0,
        )
        self.diagnostic.update(
            {"candidate_" + k: v for k, v in asdict(weights).items()}
        )
        self.diagnostic.update(
            {"actual_" + k: v for k, v in asdict(actual_weights).items()}
        )
        self.pending = state, weights, term, horizon
        return dict(weights=weights, goal_precision=term) if actual else {}

    def evaluate(
        self,
        pending,
        diagnostic,
        state,
        solver_state,
        solver_horizon,
        previous,
        result,
        timestamp,
        phase,
        extra,
    ):
        row, pred, fault = super().evaluate(
            pending,
            diagnostic,
            state,
            solver_state,
            solver_horizon,
            previous,
            result,
            timestamp,
            phase,
            extra,
        )
        term = pending[2]
        row["actual_goal_cost"] = (
            goal_cost(
                term if self.mode == "adaptive" else None, result.predicted_states
            )
            if result.success
            else None
        )
        row["candidate_goal_cost"] = (
            goal_cost(term, pred["predicted_states"])
            if not fault and (self.shadow or self.mode == "adaptive")
            else None
        )
        pred.update(
            study_arm=self.study_mode,
            actual_arm=diagnostic["study_actual_arm"],
            actual_beta=diagnostic["actual_beta"],
            candidate_beta=diagnostic["candidate_beta"],
            candidate_model_goal=asdict(term) if term else None,
            actual_goal_cost=row["actual_goal_cost"],
            candidate_goal_cost=row["candidate_goal_cost"],
        )
        return row, pred, fault
