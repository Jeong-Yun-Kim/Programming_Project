"""Transport-independent optimization input and diagnostic result types."""

from dataclasses import dataclass, field

import numpy as np


@dataclass(frozen=True)
class ReferenceHorizon:
    """Exactly N+1 physical body state references in a single supervised segment."""

    trajectory_id: str
    segment_id: int
    states: np.ndarray
    points: tuple
    frame_id: str = 'map'


@dataclass(frozen=True)
class TrackingErrors:
    lateral: float
    yaw: float
    velocity: float


@dataclass(frozen=True)
class SolverResult:
    success: bool
    status: str
    backend_status: str = ''
    solve_time_ms: float = 0.0
    iterations: int = 0
    objective_value: float | None = None
    first_acceleration: float | None = None
    first_steering: float | None = None
    predicted_states: np.ndarray = field(default_factory=lambda: np.empty((0, 4)))
    predicted_controls: np.ndarray = field(default_factory=lambda: np.empty((0, 2)))
    max_constraint_violation: float | None = None
    initial_errors: TrackingErrors | None = None
    terminal_errors: TrackingErrors | None = None
    warm_start_used: bool = False
    warm_start_reset_reason: str | None = None
