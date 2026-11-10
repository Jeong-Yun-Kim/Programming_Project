"""Deterministic common NMPC correctness, reference and failure regressions."""

from dataclasses import replace
import math
from pathlib import Path
import sys
from types import SimpleNamespace as NS

import numpy as np
import pytest

ROOT = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(ROOT / 'ros2_ws/src/project_support'), str(ROOT / 'scripts')]
from project_support.nmpc.config import load_config  # noqa: E402,I100
from project_support.nmpc.model import step, tracking_errors  # noqa: E402,I100
from project_support.nmpc.reference import reference_horizon  # noqa: E402,I100
from project_support.nmpc.shadow import input_gate, RoadReferenceTracker  # noqa: E402,I100
from project_support.nmpc.solver import classify_status, KinematicNMPC  # noqa: E402,I100
from project_support.nmpc.weights import NMPCWeights  # noqa: E402,I100
from project_support.reference_trajectory import (  # noqa: E402,I100
    ReferencePoint, ReferenceTrajectory)
from validate_nmpc import case  # noqa: E402,I100


def road_message(values):
    points = [
        NS(
            pose=NS(
                position=NS(x=x, y=y),
                orientation=NS(x=0.0, y=0.0, z=math.sin(yaw / 2), w=math.cos(yaw / 2)),
            ),
            longitudinal_velocity_mps=v,
            time_from_start=NS(sec=0, nanosec=0),
        )
        for x, y, yaw, v in values
    ]
    return NS(header=NS(frame_id='map', stamp=NS(sec=10, nanosec=0)), points=points)


@pytest.fixture(scope='module')
def config():
    return load_config(ROOT / 'configs/nmpc_shadow.yaml', ROOT / 'configs/carla.yaml')[0]


@pytest.fixture(scope='module')
def solver(config):
    return KinematicNMPC(config)


@pytest.mark.parametrize(
    'name', ['straight', 'positive_curve', 'negative_curve', 'stop', 'reverse', 'yaw_wrap']
)
def test_cases_and_model_consistency(solver, config, name):
    solver.reset('TEST')
    state, ref = case(name, config)
    result = solver.solve(state, ref)
    assert result.success, result
    assert result.predicted_states.shape == (21, 4)
    assert result.predicted_controls.shape == (20, 2)
    assert ref.states.shape == (21, 4)
    assert ref.points[-1].t - ref.points[0].t == pytest.approx(2.0)
    assert np.isfinite(result.predicted_states).all()
    assert result.predicted_states[0] == pytest.approx(state, abs=1e-6)
    for x, u, next_x in zip(
        result.predicted_states, result.predicted_controls, result.predicted_states[1:]
    ):
        assert step(x, u, config.dt, config.wheelbase) == pytest.approx(next_x, abs=1e-6)
    assert result.max_constraint_violation < config.acceptable_violation
    if name == 'straight':
        assert result.first_acceleration > 0
        assert abs(result.first_steering) < 1e-5
    elif name in ('positive_curve', 'yaw_wrap'):
        assert result.first_steering > 0
    elif name == 'negative_curve':
        assert result.first_steering < 0
    elif name == 'stop':
        assert result.first_acceleration < 0
    elif name == 'reverse':
        assert result.first_acceleration < 0
        assert np.max(result.predicted_states[:, 3]) < 0
        assert result.predicted_states[-1, 0] < state[0]
        assert abs(result.predicted_states[-1, 2]) < 1e-5


@pytest.mark.parametrize(
    'lateral,heading,sign', [(0.5, 0, -1), (-0.5, 0, 1), (0, 0.15, -1), (0, -0.15, 1)]
)
def test_correction_direction(solver, config, lateral, heading, sign):
    state, ref = case('straight', config, lateral=lateral, heading=heading)
    solver.reset('TEST')
    result = solver.solve(state, ref)
    assert result.success
    assert result.first_steering * sign > 0


def test_all_constraints_with_nonzero_previous_input(solver, config):
    state, ref = case('positive_curve', config, lateral=-0.8, heading=-0.2)
    previous = (0.4, -0.2)
    solver.reset('TEST')
    result = solver.solve(state, ref, previous)
    assert result.success
    x, u, tol = result.predicted_states, result.predicted_controls, 1e-6
    assert x[:, 3].min() >= config.v_min - tol
    assert x[:, 3].max() <= config.v_max + tol
    assert u[:, 0].min() >= config.a_min - tol
    assert u[:, 0].max() <= config.a_max + tol
    assert abs(u[:, 1]).max() <= config.delta_max + tol
    assert (
        abs(np.diff(np.r_[previous[1], u[:, 1]]) / config.dt).max() <= config.delta_rate_max + tol
    )


def test_warm_start_and_identity_reset(solver, config):
    state, ref = case('straight', config)
    solver.reset('TEST')
    first = solver.solve(state, ref, timestamp=1.0)
    second = solver.solve(state, ref, timestamp=1.1)
    assert first.success and second.success
    assert not first.warm_start_used and second.warm_start_used
    third = solver.solve(state, replace(ref, trajectory_id='new'), timestamp=1.2)
    assert third.success and not third.warm_start_used
    assert third.warm_start_reset_reason == 'TRAJECTORY_OR_SEGMENT_CHANGED'


@pytest.mark.parametrize('kind', ['time', 'jump', 'segment', 'failure'])
def test_warm_reset(solver, config, kind):
    state, ref = case('straight', config)
    solver.reset('TEST')
    assert solver.solve(state, ref, timestamp=1.0).success
    now = 1.1
    if kind == 'time':
        now = 2.0
    elif kind == 'jump':
        state[0] += 6.0
    elif kind == 'segment':
        ref = replace(
            ref, segment_id=1, points=tuple(replace(p, segment_id=1) for p in ref.points)
        )
    else:
        solver.solve([math.nan, 0, 0, 1], ref)
    result = solver.solve(state, ref, timestamp=now)
    assert result.success and not result.warm_start_used


@pytest.mark.parametrize(
    'value,status', [(math.nan, 'NAN_INPUT'), (math.inf, 'INF_INPUT'), (-math.inf, 'INF_INPUT')]
)
@pytest.mark.parametrize('target', ['state', 'previous', 'reference', 'time'])
def test_invalid_input(solver, config, value, status, target):
    state, ref = case('straight', config)
    previous, now = [0.0, 0.0], 1.0
    if target == 'state':
        state[0] = value
    elif target == 'previous':
        previous[1] = value
    elif target == 'time':
        now = value
    else:
        states = ref.states.copy()
        states[4, 2] = value
        ref = replace(ref, states=states)
    result = solver.solve(state, ref, previous, timestamp=now)
    assert not result.success and result.status == status
    assert result.predicted_states.size == 0


def test_off_by_one_rejected(solver, config):
    state, ref = case('straight', config)
    result = solver.solve(state, replace(ref, states=ref.states[:-1], points=ref.points[:-1]))
    assert result.status == 'INVALID_REFERENCE'


def test_yaw_wrap_error():
    errors = tracking_errors([0, 0, -math.pi + 0.01, -1], [0, 0, math.pi - 0.01, -0.5])
    assert errors.yaw == pytest.approx(0.02)
    assert errors.velocity == -0.5


def test_initial_constraint_infeasible(solver, config):
    state, ref = case('straight', config)
    state[3] = config.v_max + 1
    result = solver.solve(state, ref)
    assert not result.success
    assert result.status == 'INFEASIBLE'


@pytest.mark.parametrize('name,speed', [('straight', -0.003), ('reverse', 0.003)])
def test_measured_stop_rollback_is_preserved(solver, config, name, speed):
    state, ref = case(name, config)
    state[3] = speed
    solver.reset('TEST')
    result = solver.solve(state, ref)
    assert result.success, result
    assert result.predicted_states[0, 3] == pytest.approx(speed, abs=1e-7)
    assert np.min(result.predicted_states[1:, 3] * ref.points[0].direction) >= -1e-7


@pytest.mark.parametrize(
    'backend,expected',
    [
        ('Maximum_Iterations_Exceeded', 'MAX_ITERATIONS'),
        ('Maximum_WallTime_Exceeded', 'SOLVER_TIMEOUT'),
        ('Invalid_Number_Detected', 'NUMERICAL_FAILURE'),
        ('Infeasible_Problem_Detected', 'INFEASIBLE'),
    ],
)
def test_failure_classification(backend, expected):
    assert classify_status(backend) == expected


@pytest.mark.parametrize('option,value,expected', [
    ('max_iterations', 1, 'MAX_ITERATIONS'),
    ('timeout_s', 1e-9, 'SOLVER_TIMEOUT')])
def test_backend_limit_failures(config, option, value, expected):
    solver = KinematicNMPC(replace(config, **{option: value}))
    state, reference = case('positive_curve', config, lateral=.7)
    result = solver.solve(state, reference)
    assert not result.success and result.status == expected
    assert solver._previous is None


def test_fixed_weights_injected_without_another_solver(solver, config):
    state, ref = case('straight', config)
    solver.reset('TEST')
    normal = solver.solve(state, ref)
    solver.reset('TEST')
    effort = solver.solve(state, ref, weights=replace(NMPCWeights(), q_a=1000.0))
    assert normal.success and effort.success
    assert effort.first_acceleration < normal.first_acceleration


def test_projection_context_and_snapshot_change(config):
    tracker = RoadReferenceTracker()
    message = road_message([(i * 0.5, 0, 0, 2.0) for i in range(40)])
    first = tracker.horizon(message, (1.0, 0, 0, 2.0), config)
    context = tracker.context
    second = tracker.horizon(message, (1.1, 0, 0, 2.0), config)
    assert tracker.context.trajectory_id == context.trajectory_id
    assert tracker.context.s > context.s
    assert first.trajectory_id == second.trajectory_id
    new_message = road_message([(i * 0.5, 0, 0, 2.0) for i in range(40)])
    new_message.header.stamp.sec += 1
    third = tracker.horizon(new_message, (1.2, 0, 0, 2.0), config)
    assert third.trajectory_id != first.trajectory_id


@pytest.mark.parametrize('residue', [3e-15, -3e-15, 0.])
def test_red_numerical_stop_and_green_restart_solve(config, residue):
    tracker = RoadReferenceTracker()
    red = road_message([(0, 0, 0, 1.), (1., 0, 0, residue), (1.01, 0, 0, 0.)])
    horizon = tracker.horizon(red, (0., 0., 0., 1.), config)
    assert tracker.reference.duration == pytest.approx(2.)
    assert all(math.isfinite(p.t) and p.t <= 2. for p in horizon.points)
    assert horizon.points[-1].is_stop and not horizon.points[-1].is_final_goal
    solver = KinematicNMPC(config)
    assert solver.solve((0., 0., 0., 1.), horizon).success
    stopped = tracker.horizon(red, (1., 0., 0., 0.), config)
    assert np.all(stopped.states[:, 3] == 0.)
    assert all(p.is_stop and not p.is_final_goal for p in stopped.points)
    assert solver.solve((1., 0., 0., 0.), stopped).success
    green = road_message([(i * .5, 0, 0, 1.) for i in range(20)])
    green.header.stamp.sec += 1
    moving = tracker.horizon(green, (1., 0., 0., 0.), config)
    assert moving.trajectory_id != stopped.trajectory_id
    assert np.all(moving.states[:, 3] == 1.)
    result = solver.solve((1., 0., 0., 0.), moving)
    assert result.success and result.first_acceleration > 0.


def test_cusp_is_held_and_final_goal_not_fabricated(config):
    points = (
        ReferencePoint(0, 0, 0, 0, 1.0, 0, 1, 0),
        ReferencePoint(1, 0.5, 0, 0, 0.0, 0, 1, 0, True, True),
        ReferencePoint(2, 0.5, 0, 0, 0.0, 0, -1, 1, True, True),
        ReferencePoint(3, 0, 0, 0, -1.0, 0, -1, 1),
    )
    ref = ReferenceTrajectory('cusp', 'test', 'map', points)
    hit = ref.project(0, 0, frame_id='map', segment_id=0)
    horizon = reference_horizon(ref, hit, config)
    assert len(horizon.points) == 21
    assert all(p.segment_id == 0 for p in horizon.points)
    assert horizon.points[-1].is_cusp and horizon.points[-1].is_stop
    assert not ref.goal_in_horizon(hit, 0.1, 21)


@pytest.mark.parametrize(
    'phase,state,reference,now,wall,expected',
    [
        ('PARKING', None, None, 10.0, 10.0, 'NMPC_SHADOW_ROAD_INACTIVE'),
        ('ROAD_DRIVING', None, None, 10.0, 10.0, 'WAITING_FOR_STATE'),
        ('ROAD_DRIVING', {}, None, 10.0, 10.0, 'WAITING_FOR_REFERENCE'),
        ('ROAD_DRIVING', {'stamp': 8.0}, {}, 10.0, 10.0, 'STALE_STATE'),
        ('ROAD_DRIVING', {}, {'receipt': 7.0}, 10.0, 10.0, 'STALE_REFERENCE'),
        ('ROAD_DRIVING', {}, {'stamp': 7.0}, 10.0, 10.0, 'STALE_REFERENCE'),
        ('ROAD_DRIVING', {}, {'invalid': True}, 10.0, 10.0, 'INVALID_REFERENCE'),
        ('ROAD_DRIVING', {}, {'stamp': 11.0}, 10.0, 10.0, 'STALE_REFERENCE'),
        ('ROAD_DRIVING', {}, {}, 10.0, 10.0, None),
    ],
)
def test_shadow_freshness(phase, state, reference, now, wall, expected):
    settings = load_config(ROOT / 'configs/nmpc_shadow.yaml', ROOT / 'configs/carla.yaml')[2]

    def entry(overrides):
        return None if overrides is None else dict({'stamp': 10.0, 'receipt': 10.0}, **overrides)

    assert input_gate(phase, entry(state), entry(reference), now, wall, settings) == expected
