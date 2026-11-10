"""Consume the existing reference contract without changing its semantics."""

import numpy as np

from .data import ReferenceHorizon


def reference_horizon(reference, projection, config):
    """Include the current projection and N future state nodes, never N only."""
    if reference.frame_id != 'map':
        raise ValueError('NMPC needs map-frame reference')
    points = reference.sample_horizon(projection, dt=config.dt, count=config.N + 1)
    states = np.array([(p.x, p.y, p.yaw, p.v_ref) for p in points], dtype=float)
    states.setflags(write=False)
    return ReferenceHorizon(reference.trajectory_id, projection.segment_id, states, points)
