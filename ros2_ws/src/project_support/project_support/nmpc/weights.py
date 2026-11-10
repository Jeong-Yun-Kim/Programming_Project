"""Injectable fixed weights; no scheduling policy is implemented here."""

from dataclasses import astuple, dataclass
import math


@dataclass(frozen=True)
class NMPCWeights:
    """Initial engineering weights, not yet tuned."""

    q_y: float = 4.0
    q_psi: float = 3.0
    q_v: float = 2.0
    q_a: float = 0.1
    r_delta: float = 0.2
    q_jerk: float = 0.05
    q_steer_rate: float = 0.2
    q_lateral_accel: float = 0.0
    terminal_y: float = 8.0
    terminal_psi: float = 6.0
    terminal_v: float = 4.0

    def __post_init__(self):
        if not all(math.isfinite(v) and v >= 0 for v in astuple(self)):
            raise ValueError('Weights must be finite and nonnegative')

    def values(self):
        return astuple(self)
