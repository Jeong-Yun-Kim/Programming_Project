"""Prepare a model-only rear-axle view without mutating the source reference."""

from dataclasses import replace

import numpy as np

from project_support.reference_trajectory import with_curvature

from .data import ReferenceHorizon


def model_state(body_state, to_axle):
    """Reuse HybridAStar.axle and retain physical yaw and signed longitudinal v."""
    return np.r_[to_axle(body_state), body_state[3]]


def model_horizon(body_horizon, to_axle):
    """Convert a private 21-node copy using the existing planner coordinate map."""
    converted = []
    for point in body_horizon.points:
        x, y, yaw = to_axle((point.x, point.y, point.yaw))
        converted.append(replace(point, x=float(x), y=float(y), yaw=float(yaw)))
    points = with_curvature(converted)
    states = np.array([(p.x, p.y, p.yaw, p.v_ref) for p in points])
    states.setflags(write=False)
    return ReferenceHorizon(
        body_horizon.trajectory_id + '/model_point=rear_axle',
        body_horizon.segment_id,
        states,
        points,
        body_horizon.frame_id,
    )


def actor_predictions(rear_states, to_origin, direction):
    """Reuse planner inverse geometry while retaining exact yaw and signed speed."""
    return np.array([(*to_origin(state[:3], direction)[:2], *state[2:]) for state in rear_states])
