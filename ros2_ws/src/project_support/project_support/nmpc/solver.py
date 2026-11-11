"""Single reusable CasADi/IPOPT multiple-shooting kinematic NMPC core."""

import math
import time

import casadi as ca
import numpy as np

from .data import SolverResult
from .model import symbolic_step, tracking_errors
from .weights import NMPCWeights


def classify_status(status):
    if status in ('Solve_Succeeded', 'Solved_To_Acceptable_Level'):
        return 'SUCCESS'
    if status == 'Infeasible_Problem_Detected':
        return 'INFEASIBLE'
    if status == 'Maximum_Iterations_Exceeded':
        return 'MAX_ITERATIONS'
    if status in ('Maximum_CpuTime_Exceeded', 'Maximum_WallTime_Exceeded'):
        return 'SOLVER_TIMEOUT'
    return 'NUMERICAL_FAILURE'


class KinematicNMPC:
    """Serial optimizer; caller owns cadence, freshness and road/parking authority."""

    def __init__(self, config, weights=NMPCWeights()):
        self.config, self.weights = config, weights
        self._previous = None
        self._reset_reason = 'INITIAL'
        self._build()

    def reset(self, reason):
        self._previous = None
        self._reset_reason = reason

    def _build(self):
        c, n = self.config, self.config.N
        x, u = ca.SX.sym('x', 4, n + 1), ca.SX.sym('u', 2, n)
        initial, ref = ca.SX.sym('initial', 4), ca.SX.sym('ref', 4, n + 1)
        previous, w = ca.SX.sym('previous', 2), ca.SX.sym('weights', 11)
        goal = ca.SX.sym('actual_goal', 7)
        goal_mask = ca.SX.sym('goal_node_beta', n + 1)

        def errors(k):
            diff = x[:, k] - ref[:, k]
            lateral = -ca.sin(ref[2, k]) * diff[0] + ca.cos(ref[2, k]) * diff[1]
            yaw = ca.atan2(ca.sin(diff[2]), ca.cos(diff[2]))
            return lateral, yaw, diff[3]

        cost, constraints = 0, [x[:, 0] - initial]
        for k in range(n):
            ey, ep, ev = errors(k)
            delta_u = (u[:, k] - (previous if k == 0 else u[:, k - 1])) / c.dt
            lateral_acc = x[3, k] ** 2 / c.wheelbase * ca.tan(u[1, k])
            cost += (
                w[0] * ey**2
                + w[1] * ep**2
                + w[2] * ev**2
                + w[3] * u[0, k] ** 2
                + w[4] * u[1, k] ** 2
                + w[5] * delta_u[0] ** 2
                + w[6] * delta_u[1] ** 2
                + w[7] * lateral_acc**2
            )
            constraints.append(
                x[:, k + 1] - symbolic_step(x[:, k], u[:, k], c.dt, c.wheelbase, ca)
            )
        ey, ep, ev = errors(n)
        cost += w[8] * ey**2 + w[9] * ep**2 + w[10] * ev**2
        # Parameter-only objective extension: same dynamics/constraints/solver.
        # The mask is beta at the first clamped goal node and zero elsewhere.
        for k in range(n + 1):
            diff = x[:, k] - goal[:4]
            yaw = ca.atan2(ca.sin(diff[2]), ca.cos(diff[2]))
            cost += goal_mask[k] * (goal[4] * (diff[0]**2 + diff[1]**2)
                                    + goal[5] * yaw**2 + goal[6] * diff[3]**2)
        for k in range(n):
            constraints.append((u[1, k] - (previous[1] if k == 0 else u[1, k - 1])) / c.dt)
        variables = ca.vertcat(ca.vec(x), ca.vec(u))
        parameters = ca.vertcat(initial, ca.vec(ref), previous, w, goal, goal_mask)
        self._solver = ca.nlpsol(
            'common_kinematic_nmpc',
            'ipopt',
            {'x': variables, 'p': parameters, 'f': cost, 'g': ca.vertcat(*constraints)},
            {
                'print_time': False,
                'error_on_fail': False,
                'ipopt.print_level': 0,
                'ipopt.sb': 'yes',
                'ipopt.max_iter': c.max_iterations,
                'ipopt.max_wall_time': c.timeout_s,
                'ipopt.tol': c.tolerance,
                'ipopt.constr_viol_tol': c.tolerance,
                'ipopt.acceptable_tol': c.tolerance,
                'ipopt.bound_relax_factor': 0.0,
            },
        )
        self._nx = 4 * (n + 1)
        self._lb = np.full(self._nx + 2 * n, -np.inf)
        self._ub = np.full_like(self._lb, np.inf)
        self._lb[3: self._nx: 4], self._ub[3: self._nx: 4] = c.v_min, c.v_max
        self._lb[self._nx:: 2], self._ub[self._nx:: 2] = c.a_min, c.a_max
        self._lb[self._nx + 1:: 2], self._ub[self._nx + 1:: 2] = -c.delta_max, c.delta_max
        self._lbg = np.r_[np.zeros(self._nx), np.full(n, -c.delta_rate_max)]
        self._ubg = np.r_[np.zeros(self._nx), np.full(n, c.delta_rate_max)]

    def _failure(self, status, detail=''):
        self.reset(status)
        return SolverResult(False, status, backend_status=detail, warm_start_reset_reason=status)

    def solve(self, state, reference, u_prev=(0.0, 0.0), *, timestamp=None, weights=None,
              goal_precision=None):
        """Solve one snapshot; never import ROS, issue commands or select gears."""
        c = self.config
        try:
            state, previous = np.asarray(state, dtype=float), np.asarray(u_prev, dtype=float)
            refs = np.asarray(reference.states, dtype=float)
        except (TypeError, ValueError, AttributeError) as error:
            return self._failure('INVALID_REFERENCE', str(error))
        for values in (state, previous, refs, np.asarray([timestamp or 0.0])):
            if np.isnan(values).any():
                return self._failure('NAN_INPUT')
            if np.isinf(values).any():
                return self._failure('INF_INPUT')
        if state.shape != (4,) or previous.shape != (2,):
            return self._failure('INVALID_STATE', 'Expected state[4] and previous input[2]')
        if (
            refs.shape != (c.N + 1, 4)
            or len(reference.points) != c.N + 1
            or reference.frame_id != 'map'
            or not reference.trajectory_id
        ):
            return self._failure('INVALID_REFERENCE', 'Expected N+1 map state nodes')
        points = reference.points
        if (
            any(
                p.segment_id != reference.segment_id or p.direction != points[0].direction
                for p in points
            )
            or any(abs((b.t - a.t) - c.dt) > 1e-7 for a, b in zip(points, points[1:]))
            or not np.allclose(
                refs, [(p.x, p.y, p.yaw, p.v_ref) for p in points], rtol=0, atol=1e-10
            )
        ):
            return self._failure(
                'INVALID_REFERENCE', 'Inconsistent segment, timing or state metadata'
            )
        if self._previous is not None:
            old = self._previous
            if old['identity'] != (reference.trajectory_id, reference.segment_id):
                self.reset('TRAJECTORY_OR_SEGMENT_CHANGED')
            elif np.linalg.norm(state[:2] - old['state'][:2]) > c.localization_jump_m:
                self.reset('LOCALIZATION_JUMP')
            elif (
                timestamp is not None
                and old['time'] is not None
                and not 0 < timestamp - old['time'] <= c.time_discontinuity_s
            ):
                self.reset('TIME_DISCONTINUITY')
        warm = self._previous is not None
        reason = None if warm else self._reset_reason
        if warm:
            old_x, old_u = self._previous['x'], self._previous['u']
            guess = np.r_[
                np.vstack((old_x[1:], old_x[-1])).ravel(),
                np.vstack((old_u[1:], old_u[-1])).ravel(),
            ]
        else:
            guess = np.r_[np.tile(state, c.N + 1), np.zeros(2 * c.N)]
        lb, ub = self._lb.copy(), self._ub.copy()
        # Preserve the measured initial signed speed, including tiny rollback at
        # a stop. Future states obey the active segment's direction. Applying a
        # sign bound also to x[0] would contradict the measurement equality.
        if points[0].direction > 0:
            lb[7: self._nx: 4] = 0.0
        else:
            ub[7: self._nx: 4] = 0.0
        w = weights if weights is not None else self.weights
        try:
            goal_params = (goal_precision.parameters(reference, c.N + 1)
                           if goal_precision is not None else [0.0] * (c.N + 8))
        except (ValueError, AttributeError, TypeError) as error:
            return self._failure('INVALID_REFERENCE', str(error))
        params = np.r_[state, refs.ravel(), previous, w.values(), goal_params]
        start = time.perf_counter()
        try:
            solution = self._solver(
                x0=guess, p=params, lbx=lb, ubx=ub, lbg=self._lbg, ubg=self._ubg
            )
            elapsed = (time.perf_counter() - start) * 1000
            stats = self._solver.stats()
            z = np.asarray(solution['x']).reshape(-1)
            g = np.asarray(solution['g']).reshape(-1)
            objective = float(solution['f'])
            backend = stats['return_status']
            status = classify_status(backend)
            violation = float(
                max(
                    0, np.max(lb - z), np.max(z - ub), np.max(self._lbg - g), np.max(g - self._ubg)
                )
            )
            if not (np.isfinite(z).all() and np.isfinite(g).all() and math.isfinite(objective)):
                status = 'NUMERICAL_FAILURE'
                violation, objective = None, None
            elif status == 'SUCCESS' and violation > c.acceptable_violation:
                status = 'CONSTRAINT_VIOLATION'
            x, u = z[: self._nx].reshape((-1, 4)), z[self._nx:].reshape((-1, 2))
            finite = np.isfinite(x).all() and np.isfinite(u).all()
            result = SolverResult(
                success=status == 'SUCCESS',
                status=status,
                backend_status=backend,
                solve_time_ms=elapsed,
                iterations=int(stats.get('iter_count', 0)),
                objective_value=objective,
                first_acceleration=float(u[0, 0]) if finite else None,
                first_steering=float(u[0, 1]) if finite else None,
                predicted_states=x if finite else np.empty((0, 4)),
                predicted_controls=u if finite else np.empty((0, 2)),
                max_constraint_violation=violation,
                initial_errors=tracking_errors(state, refs[0]),
                terminal_errors=tracking_errors(x[-1], refs[-1]) if finite else None,
                warm_start_used=warm,
                warm_start_reset_reason=reason,
            )
        except RuntimeError as error:
            result = SolverResult(
                False,
                'NUMERICAL_FAILURE',
                backend_status=str(error),
                solve_time_ms=(time.perf_counter() - start) * 1000,
                warm_start_used=warm,
                warm_start_reset_reason=reason,
            )
        if result.success:
            self._previous = {
                'identity': (reference.trajectory_id, reference.segment_id),
                'state': state.copy(),
                'time': timestamp,
                'x': result.predicted_states.copy(),
                'u': result.predicted_controls.copy(),
            }
        else:
            self.reset('PREVIOUS_SOLVER_FAILURE')
        return result
