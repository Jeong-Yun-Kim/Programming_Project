"""Validated common solver configuration and repository parameter provenance."""

from dataclasses import asdict, dataclass
import math
from pathlib import Path

import yaml

from .weights import NMPCWeights


@dataclass(frozen=True)
class NMPCConfig:
    """Wheelbase is explicit; the application loads the CARLA source of truth."""

    wheelbase: float
    dt: float = 0.1
    N: int = 20
    v_min: float = -1.0
    v_max: float = 11.11
    a_min: float = -1.0
    a_max: float = 1.0
    delta_max: float = 0.7
    delta_rate_max: float = math.radians(40)
    max_iterations: int = 100
    timeout_s: float = 0.08
    tolerance: float = 1e-6
    acceptable_violation: float = 1e-5
    localization_jump_m: float = 5.0
    time_discontinuity_s: float = 0.5

    def __post_init__(self):
        if not all(math.isfinite(v) for v in asdict(self).values()):
            raise ValueError('Configuration must be finite')
        if (
            type(self.N) is not int
            or self.N < 1
            or type(self.max_iterations) is not int
            or self.max_iterations < 1
            or not self.v_min < 0 < self.v_max
            or not self.a_min < 0 < self.a_max
            or not 0 < self.delta_max < math.pi / 2
        ):
            raise ValueError('Invalid horizon or constraint bounds')
        if any(
            getattr(self, key) <= 0
            for key in (
                'wheelbase',
                'dt',
                'delta_rate_max',
                'timeout_s',
                'tolerance',
                'acceptable_violation',
                'localization_jump_m',
                'time_discontinuity_s',
            )
        ):
            raise ValueError('Model and solver thresholds must be positive')


def load_config(path, vehicle_path):
    """Read shadow-only parameters without editing any authoritative config."""
    raw = yaml.safe_load(Path(path).read_text())
    vehicle = yaml.safe_load(Path(vehicle_path).read_text())
    config = NMPCConfig(
        wheelbase=vehicle['wheelbase'], **raw['model'], **raw['constraints'], **raw['solver']
    )
    weights = NMPCWeights(**raw['weights'])
    shadow = raw['shadow']
    if not all(math.isfinite(v) and v > 0 for v in shadow.values()):
        raise ValueError('Shadow timing/alarm thresholds must be finite and positive')
    return config, weights, shadow
