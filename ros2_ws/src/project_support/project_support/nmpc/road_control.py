"""Road command policy and mapping. No optimizer, ROS or vehicle writer here."""

from dataclasses import dataclass
import math

import numpy as np


MODES = ('stock', 'nmpc_shadow', 'nmpc_active')
AUTO_TOPIC = '/trajectory_follower/control_cmd'
HEARTBEAT_TOPIC = '/external/selected/heartbeat'
NMPC_TOPIC = '/project/nmpc/active/control_cmd'


def observe_signal_crossing(crossed, remaining, color):
    """Check the crossing event; later restoration behind ego is not a crossing.

    Main's existing ROS/planner signal validator remains authoritative as well.
    This observer neither sets signals nor creates braking references.
    """
    if crossed or remaining >= 0:
        return crossed
    if color != 'Green':
        raise ValueError('NON_GREEN_STOP_LINE_CROSSING: ' + color)
    return True


def road_authorized(mode, acquired, engaged, phase, released, failed):
    return (mode == 'nmpc_active' and acquired and engaged
            and phase == 'ROAD_DRIVING' and not released and not failed)


@dataclass(frozen=True)
class RoadCommand:
    stamp: float
    velocity: float
    acceleration: float
    steering: float
    jerk: float
    steering_rate: float


def command_from_solution(result, config, previous, *, solved_at, now,
                          solution_trajectory_id, trajectory_id, reference_velocity,
                          maximum_age=.1):
    """Validate before mapping; reject violations rather than silently clipping."""
    if not result.success:
        raise ValueError('SOLVER_' + result.status)
    if solution_trajectory_id != trajectory_id:
        raise ValueError('TRAJECTORY_MISMATCH')
    if not math.isfinite(reference_velocity) or not 0 <= reference_velocity <= config.v_max:
        raise ValueError('INVALID_REFERENCE_VELOCITY')
    if not math.isfinite(now) or not 0 <= now - solved_at <= maximum_age:
        raise ValueError('STALE_SOLUTION')
    states, controls = result.predicted_states, result.predicted_controls
    if states.shape != (config.N + 1, 4) or controls.shape != (config.N, 2):
        raise ValueError('INVALID_SOLUTION_SHAPE')
    if not (np.isfinite(states).all() and np.isfinite(controls).all()
            and np.isfinite(previous).all()
            and math.isfinite(result.max_constraint_violation)):
        raise ValueError('NONFINITE_SOLUTION')
    tol = config.acceptable_violation
    a, delta = float(controls[0, 0]), float(controls[0, 1])
    if (result.max_constraint_violation > tol
            or np.min(controls[:, 0]) < config.a_min - tol
            or np.max(controls[:, 0]) > config.a_max + tol
            or np.max(np.abs(controls[:, 1])) > config.delta_max + tol
            or np.min(states[1:, 3]) < -tol
            or np.max(states[:, 3]) > config.v_max + tol
            or np.max(np.abs(np.diff(np.r_[previous[1], controls[:, 1]])))
            > config.dt * config.delta_rate_max + tol):
        raise ValueError('CONSTRAINT_VIOLATION')
    if abs(a - result.first_acceleration) > tol or abs(delta - result.first_steering) > tol:
        raise ValueError('INCONSISTENT_SOLUTION')
    # Autoware's motion interface interprets this as requested movement, not
    # measured speed. Predicted x[1].v can be zero while stop-hold smoothing is
    # active, creating a pause/start deadlock. Use the actual next reference.
    return RoadCommand(now, float(reference_velocity), a, delta,
                       (a - previous[0]) / config.dt,
                       (delta - previous[1]) / config.dt)


def populate_control(message, command, stamp):
    """Autoware Control uses SI acceleration and front tire radians, left positive."""
    message.stamp = stamp
    message.lateral.stamp = stamp
    message.longitudinal.stamp = stamp
    message.longitudinal.velocity = command.velocity
    message.longitudinal.acceleration = command.acceleration
    message.longitudinal.jerk = command.jerk
    message.longitudinal.is_defined_acceleration = True
    message.longitudinal.is_defined_jerk = True
    message.lateral.steering_tire_angle = command.steering
    message.lateral.steering_tire_rotation_rate = command.steering_rate
    message.lateral.is_defined_steering_tire_rotation_rate = True
    return message
