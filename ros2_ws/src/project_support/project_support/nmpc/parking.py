"""Common-core parking consumer; gear/stop authority remains with the supervisor."""

from dataclasses import dataclass
import math

import numpy as np

from .parking_coordinates import model_horizon, model_state
from .reference import reference_horizon


MODES = ('parking_follower', 'nmpc_parking_shadow', 'nmpc_parking_active')


def bicycle_steering(left, right):
    """
    Convert two measured Ackermann wheel angles to the bicycle tire angle.

    cot(left)=R/L-track/(2L), cot(right)=R/L+track/(2L).
    Thus tan(delta)=2/(cot(left)+cot(right)). No constraint clipping is used.
    """
    if not all(math.isfinite(x) and abs(x) < math.pi / 2 for x in (left, right)):
        raise ValueError('Invalid measured front wheel angles')
    if max(abs(left), abs(right)) < 1e-5:
        return (left + right) / 2
    if left * right <= 0:
        raise ValueError('Inconsistent Ackermann front wheel signs')
    a, b = math.tan(left), math.tan(right)
    return math.atan(2 * a * b / (a + b))


def inner_wheel_steering(delta, wheelbase, front_track):
    """Map a bicycle angle to the inner Ackermann wheel without changing sign."""
    if not all(math.isfinite(v) for v in (delta, wheelbase, front_track)):
        raise ValueError('Nonfinite steering geometry')
    if wheelbase <= 0 or front_track <= 0 or abs(delta) >= math.pi / 2:
        raise ValueError('Invalid steering geometry')
    tangent = math.tan(abs(delta))
    denominator = wheelbase - front_track * tangent / 2
    if denominator <= 0:
        raise ValueError('Steering radius inside front axle')
    return math.copysign(math.atan(wheelbase * tangent / denominator), delta)


@dataclass(frozen=True)
class ParkingProposal:
    """A short-lived proposal bound to one released segment and measured gear."""

    segment_id: int
    gear: int
    stamp: float
    wall: float
    acceleration: float
    delta: float
    lease_s: float = 0.15

    def valid(self, *, now, wall, segment_id, gear, phase, owned, mode):
        values = (self.stamp, self.wall, self.acceleration, self.delta, now, wall)
        return bool(
            all(math.isfinite(x) for x in values)
            and mode == 'nmpc_parking_active'
            and owned
            and phase == 'FOLLOW'
            and self.segment_id == segment_id
            and self.gear == gear
            and 0 <= now - self.stamp <= self.lease_s
            and 0 <= wall - self.wall <= self.lease_s
        )


class ParkingNMPC:
    """Consume existing references and reset, but never advance supervisor state."""

    def __init__(self, solver, reference, mode='nmpc_parking_shadow', *, to_axle=None,
                 context_runtime=None):
        if mode not in MODES:
            raise ValueError('Unknown parking controller mode')
        self.solver, self.reference, self.mode = solver, reference, mode
        self.to_axle = to_axle
        self.context_runtime = context_runtime
        self.context = None
        self.identity = None
        self.proposal = None
        self.failure = None
        self.last_result = None
        self.last_horizon = None
        self.last_model_horizon = None
        self.last_model_state = None

    def invalidate(self, reason):
        self.proposal = None
        self.context = None
        self.solver.reset(reason)

    def solve(
        self,
        state,
        previous_input,
        *,
        segment_id,
        actual_gear,
        phase,
        owned,
        sim_time,
        wall_time,
        state_age,
        reference_age,
    ):
        """
        Check reference producer heartbeat age separately from static plan age.

        The immutable parking plan is validated at installation. Its owner must
        keep validating that same plan/scene and send fresh heartbeats. Road
        trajectory freshness has no bearing on this parking lifecycle.
        """
        identity = (segment_id, actual_gear, phase, owned)
        if identity != self.identity:
            self.invalidate('PARKING_SEGMENT_GEAR_PHASE_OR_OWNERSHIP_CHANGED')
            self.identity = identity
        if self.failure:
            raise RuntimeError(self.failure)
        self.last_result = None
        self.last_horizon = None
        self.last_model_horizon = None
        self.last_model_state = None
        try:
            if self.mode == 'parking_follower':
                raise ValueError('NMPC_DISABLED')
            if not owned:
                raise ValueError('PARKING_OWNERSHIP_INACTIVE')
            if not all(
                math.isfinite(v)
                for v in (*state, *previous_input, sim_time, wall_time, state_age, reference_age)
            ):
                raise ValueError('NONFINITE_PARKING_INPUT')
            if not 0 <= state_age <= 0.5:
                raise ValueError('STALE_PARKING_STATE')
            if not 0 <= reference_age <= 0.5:
                raise ValueError('STALE_PARKING_REFERENCE')
            segment = self.reference.segments[segment_id]
            direction = segment[0].direction
            if phase == 'FOLLOW' and actual_gear != direction:
                raise ValueError('PARKING_GEAR_MISMATCH')
            projection = self.reference.project(
                *state[:2],
                frame_id='map',
                segment_id=segment_id,
                context=self.context,
                max_distance=0.6,
            )
            horizon = reference_horizon(self.reference, projection, self.solver.config)
            self.last_horizon = horizon
            if any(
                p.segment_id != segment_id or p.direction != direction or p.v_ref * direction < 0
                for p in horizon.points
            ):
                raise ValueError('PARKING_SEGMENT_MISMATCH')
            # Global reference/projection/supervision stay at the actor origin.
            # Only this parking solver boundary uses the private model view.
            solver_state = model_state(state, self.to_axle) if self.to_axle else state
            solver_horizon = model_horizon(horizon, self.to_axle) if self.to_axle else horizon
            self.last_model_horizon = solver_horizon
            self.last_model_state = solver_state
            policy = (self.context_runtime.prepare(
                self.reference, projection, horizon, sim_time,
                model_horizon=solver_horizon, to_axle=self.to_axle)
                if self.context_runtime else {})
            result = self.solver.solve(
                solver_state, solver_horizon, previous_input, timestamp=sim_time, **policy
            )
            if self.context_runtime:
                self.context_runtime.record(state, solver_state, solver_horizon, previous_input,
                                            result, sim_time, phase, gear=actual_gear)
            self.last_result = result
            if not result.success:
                raise ValueError('PARKING_SOLVER_' + result.status)
            if (
                not np.isfinite(result.predicted_states).all()
                or not np.isfinite(result.predicted_controls).all()
                or result.max_constraint_violation is None
                or result.max_constraint_violation > self.solver.config.acceptable_violation
                or result.solve_time_ms > 100
            ):
                raise ValueError('INVALID_PARKING_SOLUTION')
            self.context = projection.context
            self.proposal = ParkingProposal(
                segment_id,
                direction,
                sim_time,
                wall_time,
                result.first_acceleration,
                result.first_steering,
            )
            return result, horizon, projection
        except (ValueError, IndexError) as error:
            self.failure = str(error)
            self.invalidate(self.failure)
            raise RuntimeError(self.failure) from error


class ParkingActuatorMap:
    """
    Reuse installed CARLA accel/brake tables and its steering normalization.

    Inverse piecewise-linear table interpolation matches the existing raw
    converter. The signed acceleration is converted to gear-relative effort;
    positive effort accelerates both forward and reverse. No gear is selected.
    """

    def __init__(self, accel_path, brake_path, max_wheel_angle, wheelbase, front_track):
        self.accel = np.loadtxt(accel_path, delimiter=',', skiprows=1)
        self.brake = np.loadtxt(brake_path, delimiter=',', skiprows=1)
        with open(accel_path) as stream:
            self.accel_speeds = np.array([float(v) for v in stream.readline().split(',')[1:]])
        with open(brake_path) as stream:
            self.brake_speeds = np.array([float(v) for v in stream.readline().split(',')[1:]])
        if not math.isfinite(max_wheel_angle) or max_wheel_angle <= 0:
            raise ValueError('Invalid measured wheel angle')
        self.max_wheel_angle = max_wheel_angle
        inner_wheel_steering(0.0, wheelbase, front_track)
        self.wheelbase, self.front_track = wheelbase, front_track

    def command(self, proposal, speed):
        if not all(math.isfinite(v) for v in (speed, proposal.acceleration, proposal.delta)):
            raise ValueError('Nonfinite parking actuation')
        effort = proposal.gear * proposal.acceleration
        accel = np.array([np.interp(abs(speed), self.accel_speeds, r[1:]) for r in self.accel])
        if effort >= accel[0]:
            throttle, brake = float(np.interp(effort, accel, self.accel[:, 0])), 0.0
        else:
            decel = np.array([np.interp(abs(speed), self.brake_speeds, r[1:]) for r in self.brake])
            throttle, brake = 0.0, float(np.interp(-effort, -decel, self.brake[:, 0]))
        steer = (
            -inner_wheel_steering(proposal.delta, self.wheelbase, self.front_track)
            / self.max_wheel_angle
        )
        if abs(steer) > 0.85:
            raise ValueError('Parking steering saturation')
        return [throttle, brake, steer, proposal.gear]
