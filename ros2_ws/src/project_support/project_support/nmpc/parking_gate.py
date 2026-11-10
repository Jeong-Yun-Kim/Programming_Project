"""Independent parking command lease; it cannot advance segments or choose gear."""

from dataclasses import dataclass
import math


@dataclass(frozen=True)
class ParkingEnvelope:
    command: tuple
    segment_id: int
    expected_gear: int
    phase: str
    reference_id: str
    created_wall: float
    state_wall: float
    lease_s: float = 0.15


class ParkingLeaseGate:
    """Fail closed on stale commands, stale state, identity changes or conflicts."""

    def __init__(self):
        self.context = None
        self.envelope = None
        self.fault = None

    def invalidate(self, context):
        if context != self.context:
            self.envelope = None
            self.context = context

    def offer(self, envelope):
        values = (*envelope.command, envelope.created_wall, envelope.state_wall, envelope.lease_s)
        if (
            len(envelope.command) != 4
            or not all(math.isfinite(x) for x in values)
            or not 0 <= envelope.command[0] <= 1
            or not 0 <= envelope.command[1] <= 1
            or not -1 <= envelope.command[2] <= 1
            or envelope.command[3] not in (-1, 1)
            or not 0 < envelope.lease_s <= 0.15
        ):
            self.fault = 'INVALID_COMMAND'
            self.envelope = None
            return
        identity = (
            envelope.segment_id,
            envelope.expected_gear,
            envelope.phase,
            envelope.reference_id,
        )
        if identity != self.context:
            self.fault = 'SEGMENT_GEAR_REFERENCE_MISMATCH'
            self.envelope = None
            return
        self.envelope = envelope

    def output(self, now, *, actual_gear, speed, state_wall, owned, exclusive):
        safe = [0.0, 1.0, 0.0, -1 if actual_gear < 0 else 1]
        if self.fault:
            return safe, self.fault
        if not owned:
            return safe, 'INACTIVE'
        if not exclusive:
            self.fault = 'OWNERSHIP_CONFLICT'
            return safe, self.fault
        if (
            not all(math.isfinite(x) for x in (now, speed, state_wall))
            or not 0 <= now - state_wall <= 0.25
        ):
            self.fault = 'STALE_STATE'
            return safe, self.fault
        e = self.envelope
        if e is None:
            return safe, 'INVALIDATED'
        if not 0 <= now - e.created_wall <= e.lease_s or not 0 <= now - e.state_wall <= 0.25:
            self.fault = 'COMMAND_EXPIRED'
            return safe, self.fault
        throttle, brake, steer, gear = e.command
        safe[2] = steer
        if e.phase != 'FOLLOW':
            if throttle != 0 or brake < 0.99:
                self.fault = 'SUPERVISOR_HOLD_VIOLATION'
                return safe, self.fault
            if gear != actual_gear and speed >= 0.08:
                self.fault = 'SHIFT_WHILE_MOVING'
                return safe, self.fault
        elif actual_gear != e.expected_gear or gear != actual_gear:
            self.fault = 'GEAR_MISMATCH'
            return safe, self.fault
        return list(e.command), 'APPLIED'
