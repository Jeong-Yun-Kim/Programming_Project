"""Shared Road/Parking policy integration and observation-only shadow evidence."""

from dataclasses import asdict, replace
import math

from .context import context_features, ContextScheduler, load_context_config
from .evidence_async import ParkingEvidence
from .goal import GoalPrecision
from .solver import KinematicNMPC


class ContextEvidence(ParkingEvidence):
    """Run shadow computation and storage serially outside the control path."""

    def write_item(self, item):
        work = item[2]
        row, prediction, fault = work()
        super().write_item((row, prediction, None))
        if fault:
            raise ValueError(fault)


class ContextRuntime:
    """Inject weights into the existing core; optional second instance cannot publish."""

    def __init__(self, root, folder, solver, weight_mode='fixed', adaptive_shadow=False):
        if weight_mode not in ('fixed', 'adaptive') or (
            adaptive_shadow and weight_mode != 'fixed'
        ):
            raise ValueError('Shadow validation requires fixed actual weights')
        self.mode, self.config = weight_mode, solver.config
        policy, self.provider = load_context_config(
            root / 'configs/context_adaptive_nmpc.yaml', solver.weights
        )
        self.scheduler = ContextScheduler(policy)
        self.shadow = KinematicNMPC(solver.config, solver.weights) if adaptive_shadow else None
        self.log = ContextEvidence(folder, 'context.csv', 'context_horizons.jsonl')
        self.last_time = None
        self.diagnostic = {}
        self.pending = None

    def prepare(
        self, reference, projection, horizon, timestamp, *, model_horizon=None, to_axle=None
    ):
        """Keep public context semantics at actor origin and goal cost in model frame."""
        self.log.check()
        f = context_features(reference, projection, horizon, self.config, self.scheduler.config)
        dt = self.config.dt if self.last_time is None else timestamp - self.last_time
        # Same-time wall refresh does not advance filter; time jumps start a new epoch.
        if dt < 0 or dt > self.config.time_discontinuity_s:
            self.scheduler.alpha = 0.0
            dt = self.config.dt
        self.last_time = timestamp
        context = self.scheduler.update(f, max(1e-9, min(dt, self.config.dt)))
        weights = self.provider.weights(context.alpha)
        if not self.provider.bounded(weights):
            raise ValueError('Adaptive weight bound violation')
        goal_term = None
        if context.beta > 0:
            goal, target = reference.final_goal, model_horizon or horizon
            if to_axle:
                x, y, yaw = to_axle((goal.x, goal.y, goal.yaw))
                goal = replace(goal, x=float(x), y=float(y), yaw=float(yaw))
            goal_term = GoalPrecision(
                goal,
                target.trajectory_id,
                target.segment_id,
                f.goal_node,
                context.beta,
                *[self.provider.goal_weights[k] for k in ('position', 'yaw', 'velocity')],
            )
        self.diagnostic = dict(
            context.diagnostics(),
            weight_mode=self.mode,
            evaluated_weight_mode=(
                'adaptive' if self.shadow or self.mode == 'adaptive' else 'fixed'
            ),
            adaptive_shadow=self.shadow is not None,
            **asdict(weights),
        )
        actual_weights = weights if self.mode == 'adaptive' else self.provider.fixed
        self.diagnostic.update({'actual_' + k: v for k, v in asdict(actual_weights).items()})
        self.diagnostic['actual_beta'] = context.beta if self.mode == 'adaptive' else 0.0
        self.diagnostic.update(
            {'goal_' + k + '_weight': v for k, v in self.provider.goal_weights.items()}
        )
        self.diagnostic.update(
            {
                'effective_goal_' + k + '_weight': context.beta * v
                for k, v in self.provider.goal_weights.items()
            }
        )
        self.pending = (context, weights, goal_term, horizon)
        return {'weights': weights, 'goal_precision': goal_term} if self.mode == 'adaptive' else {}

    def record(
        self, state, solver_state, solver_horizon, previous, result, timestamp, phase, **extra
    ):
        """Record actual and optional shadow results from exactly the same input snapshot."""
        pending, diagnostic = self.pending, self.diagnostic.copy()
        p = pending[3].points[0]
        self.diagnostic.update(
            solver_time_ms=result.solve_time_ms,
            reference_v=p.v_ref,
            e_y=result.initial_errors.lateral if result.initial_errors else None,
            sim_time=timestamp,
            phase=phase,
        )
        # Snapshots are immutable; arrays are copied before crossing the worker boundary.
        actual = tuple(float(v) for v in state)
        model = tuple(float(v) for v in solver_state)
        previous = tuple(float(v) for v in previous)
        self.log.record(
            message=lambda: self.evaluate(
                pending,
                diagnostic,
                actual,
                model,
                solver_horizon,
                previous,
                result,
                timestamp,
                phase,
                extra,
            )
        )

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
        """Evaluate a complete queued snapshot; this method has no control authority."""
        context, weights, goal_term, horizon = pending
        evaluated = result
        if self.shadow:
            evaluated = self.shadow.solve(
                solver_state,
                solver_horizon,
                previous,
                timestamp=timestamp,
                weights=weights,
                goal_precision=goal_term,
            )
        p = horizon.points[0]
        e = evaluated.initial_errors
        row = dict(
            diagnostic,
            sim_time=timestamp,
            phase=phase,
            trajectory_id=horizon.trajectory_id,
            x=float(state[0]),
            y=float(state[1]),
            yaw=float(state[2]),
            v=float(state[3]),
            reference_v=p.v_ref,
            reference_curvature=p.curvature,
            e_y=e.lateral if e else None,
            e_psi=e.yaw if e else None,
            e_v=e.velocity if e else None,
            solver_time_ms=evaluated.solve_time_ms,
            solver_status=evaluated.status,
            actual_solver_time_ms=result.solve_time_ms,
            actual_solver_status=result.status,
            nmpc_a=result.first_acceleration,
            nmpc_delta=result.first_steering,
            evaluated_a=evaluated.first_acceleration,
            evaluated_delta=evaluated.first_steering,
            previous_a=previous[0],
            previous_delta=previous[1],
            constraint_violation=evaluated.max_constraint_violation,
            **extra,
        )
        prediction = {
            'sim_time': timestamp,
            'phase': phase,
            'trajectory_id': horizon.trajectory_id,
            'segment_id': horizon.segment_id,
            'goal_node': context.features.goal_node,
            'beta': context.beta,
            'reference': [asdict(p) for p in horizon.points],
            'model_reference': solver_horizon.states.tolist(),
            'predicted_states': evaluated.predicted_states.tolist(),
            'predicted_controls': evaluated.predicted_controls.tolist(),
        }
        fault = None
        if not evaluated.success or evaluated.solve_time_ms > 100:
            fault = 'ADAPTIVE_' + ('SHADOW_' if self.shadow else '') + 'SOLVER_' + evaluated.status
        if any(isinstance(v, float) and not math.isfinite(v) for v in row.values()):
            fault = 'NONFINITE_CONTEXT_DIAGNOSTIC'
        return row, prediction, fault

    def close(self):
        self.log.close()
