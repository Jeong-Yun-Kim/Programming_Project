"""Forward Euler bicycle model using physical body yaw and signed speed."""

import math

import numpy as np

from .data import TrackingErrors


def step(state, control, dt, wheelbase):
    x, y, psi, v = state
    acceleration, delta = control
    return np.array(
        (
            x + dt * v * math.cos(psi),
            y + dt * v * math.sin(psi),
            psi + dt * v / wheelbase * math.tan(delta),
            v + dt * acceleration,
        )
    )


def symbolic_step(state, control, dt, wheelbase, ca):
    x, y, psi, v = (state[i] for i in range(4))
    return ca.vertcat(
        x + dt * v * ca.cos(psi),
        y + dt * v * ca.sin(psi),
        psi + dt * v / wheelbase * ca.tan(control[1]),
        v + dt * control[0],
    )


def tracking_errors(state, reference):
    dx, dy, dpsi, dv = np.asarray(state) - np.asarray(reference)
    psi = reference[2]
    return TrackingErrors(
        float(-math.sin(psi) * dx + math.cos(psi) * dy),
        math.atan2(math.sin(dpsi), math.cos(dpsi)),
        float(dv),
    )
