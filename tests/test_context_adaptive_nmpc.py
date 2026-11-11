"""Context semantics, continuity, goal binding and protected numerical baseline."""

from dataclasses import replace
import json
import math
from pathlib import Path
import sys

import numpy as np
import pytest

ROOT = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(ROOT / 'ros2_ws/src/project_support'), str(ROOT / 'scripts')]
from project_support.nmpc.config import load_config  # noqa: E402,I100
from project_support.nmpc.context import (  # noqa: E402
    context_features,
    ContextConfig,
    ContextFeatures,
    ContextScheduler,
    load_context_config,
)
from project_support.nmpc.context_runtime import ContextRuntime  # noqa: E402
from project_support.nmpc.goal import GoalPrecision  # noqa: E402
from project_support.nmpc.model import tracking_errors  # noqa: E402
from project_support.nmpc.reference import reference_horizon  # noqa: E402
from project_support.nmpc.solver import KinematicNMPC  # noqa: E402
from project_support.nmpc.weights import NMPCWeights  # noqa: E402
from project_support.reference_adapters import parking_reference  # noqa: E402
from project_support.reference_trajectory import FinalGoal, ReferenceTrajectory  # noqa: E402
from validate_nmpc import case  # noqa: E402


@pytest.fixture(scope='module')
def config():
    return load_config(ROOT / 'configs/nmpc_shadow.yaml', ROOT / 'configs/carla.yaml')[0]


@pytest.fixture(scope='module')
def solver(config):
    return KinematicNMPC(config)


def features(**changes):
    base = ContextFeatures(0.0, 0.0, 0.0, 1, 0, None, False, False, False, False, None, None, True)
    return replace(base, **changes)


def settled(f, count=50):
    scheduler = ContextScheduler()
    for _ in range(count):
        state = scheduler.update(f, 0.1)
    return state


@pytest.mark.parametrize('speed', [0.0, 0.5, 2.0, 8.0])
def test_constant_speed_alone_never_increases_alpha(config, speed):
    _, h = case('straight', config)
    points = tuple(replace(p, v_ref=speed, is_stop=speed == 0, curvature=0.0) for p in h.points)
    r = ReferenceTrajectory('straight', 'test', 'map', points)
    p = r.project(0.0, 0.0, frame_id='map')
    f = context_features(r, p, reference_horizon(r, p, config), config, ContextConfig())
    assert settled(f).alpha == settled(f).alpha_raw == settled(f).beta == 0


def test_curvature_robustness_and_early_preview(config):
    _, h = case('straight', config)

    def demand(curvatures):
        points = tuple(replace(p, curvature=k) for p, k in zip(h.points, curvatures))
        r = ReferenceTrajectory('curve', 'test', 'map', points)
        p = r.project(0.0, 0.0, frame_id='map')
        return settled(
            context_features(r, p, reference_horizon(r, p, config), config, ContextConfig())
        )

    assert demand([0.0] * 20 + [100.0]).alpha == 0
    preview = demand([0.0] * 10 + [0.065] * 11)
    assert preview.alpha > 0.99
    assert preview.beta == 0
    assert demand([0.025] * 21).alpha < demand([0.045] * 21).alpha


@pytest.mark.parametrize('acceleration', [-1.0, 1.0])
def test_speed_change_uses_magnitude_of_reference_acceleration(config, acceleration):
    _, h = case('straight', config)
    points = tuple(replace(p, v_ref=3 + acceleration * p.t) for p in h.points)
    r = ReferenceTrajectory('speed-change', 'test', 'map', points, speed_interpolation=False)
    p = r.project(0.0, 0.0, frame_id='map')
    f = context_features(r, p, reference_horizon(r, p, config), config, ContextConfig())
    assert f.preview_acceleration == pytest.approx(1.0)
    assert settled(f).speed_change_demand > 0.99


def test_reverse_is_moderate_and_cusp_increases():
    assert settled(features(direction=-1)).alpha == pytest.approx(0.35, abs=1e-8)
    far = settled(features(distance_to_cusp=4.0)).alpha
    approach = settled(features(distance_to_cusp=1.0)).alpha
    near = settled(features(distance_to_cusp=0.2)).alpha
    assert far == 0 < approach < near
    assert near > 0.99


def test_alpha_slew_and_asymmetric_exit():
    scheduler = ContextScheduler()
    up = [scheduler.update(features(preview_curvature=0.2), 0.1).alpha for _ in range(10)]
    down = [scheduler.update(features(), 0.1).alpha for _ in range(30)]
    assert all(0 <= b - a <= 0.3 + 1e-12 for a, b in zip([0.0] + up, up))
    assert all(-0.15 - 1e-12 <= b - a <= 0 for a, b in zip([up[-1]] + down, down))
    assert up[4] > 0.85 and down[4] > 0.4 and down[-1] < 0.03


@pytest.mark.parametrize(
    'condition',
    [
        {'final_goal_valid': False},
        {'final_segment': False},
        {'goal_in_horizon': False},
        {'trajectory_match': False},
        {'goal_node': None},
    ],
)
def test_beta_gate_removes_previous_demand_immediately(condition):
    eligible = features(
        final_goal_valid=True,
        final_segment=True,
        goal_in_horizon=True,
        distance_to_final_goal=0.3,
        goal_node=10,
        goal_horizon_margin_s=1.0,
    )
    scheduler = ContextScheduler()
    assert scheduler.update(eligible, 0.1).beta == 1
    assert scheduler.update(replace(eligible, **condition), 0.1).beta == 0


@pytest.mark.parametrize(
    'label', ['normal_road', 'curve', '2413_RED', '2395_GREEN', 'Parking_Approach']
)
def test_road_stops_are_not_actual_parking_goals(config, label):
    _, h = case('stop', config)
    end = h.points[-1]
    r = ReferenceTrajectory(
        label, 'road', 'map', h.points, final_goal=FinalGoal('external', end.x, end.y, end.yaw)
    )
    p = r.project(end.x, end.y, frame_id='map')
    f = context_features(r, p, reference_horizon(r, p, config), config, ContextConfig())
    assert f.final_goal_valid and not f.final_segment and not f.goal_in_horizon
    assert settled(f).beta == 0


@pytest.fixture
def parking():
    path = [
        [0.0, 0.0, 0.0, 1],
        [3.0, 0.0, 0.0, 1],
        [0.0, 0.0, 0.0, -1],
        [3.0, 0.0, 0.0, 1],
        [0.0, 0.0, 0.0, -1],
    ]
    return parking_reference(
        path, trajectory_id='frfr', final_goal=FinalGoal('bay', 0, 0, 0), dt=None
    )


@pytest.mark.parametrize('sid', [0, 1, 2])
@pytest.mark.parametrize('near_cusp', [False, True])
def test_all_nonfinal_segments_and_cusps_have_zero_beta(parking, config, sid, near_cusp):
    s = parking.segments[sid]
    point = s[-1] if near_cusp else s[0]
    p = parking.project(point.x, point.y, frame_id='map', segment_id=sid)
    f = context_features(
        parking, p, reference_horizon(parking, p, config), config, ContextConfig()
    )
    assert not f.final_segment and not f.goal_in_horizon and settled(f).beta == 0


def test_final_segment_horizon_gate_ramp_and_clamped_node(parking, config):
    def extract(x):
        p = parking.project(x, 0.0, frame_id='map', segment_id=3)
        h = reference_horizon(parking, p, config)
        return h, context_features(parking, p, h, config, ContextConfig())

    _, far = extract(2.0)
    assert far.final_segment and not far.goal_in_horizon and settled(far).beta == 0
    h, near = extract(0.25)
    assert near.goal_in_horizon and settled(near).beta == 1
    assert 0 < near.goal_node < config.N
    assert all(p.is_final_goal and p.v_ref == 0 and p.x == 0 for p in h.points[near.goal_node:])
    values = [
        settled(replace(near, distance_to_final_goal=d)).beta for d in np.linspace(1.5, 0.5, 101)
    ]
    assert values[0] == 0 and values[-1] == 1
    assert all(0 <= b - a <= 0.0151 for a, b in zip(values, values[1:]))
    p = parking.project(0.3, 0.0, frame_id='map', segment_id=3)
    mismatch = context_features(
        parking, replace(p, trajectory_id='stale'), h, config, ContextConfig()
    )
    assert not mismatch.trajectory_match and settled(mismatch).beta == 0


def test_weight_midpoint_bounds_and_continuity():
    _, provider = load_context_config(ROOT / 'configs/context_adaptive_nmpc.yaml')
    assert provider.weights(0.5).values() == pytest.approx(NMPCWeights().values(), abs=1e-14)
    for a in np.linspace(0, 1, 101):
        w = provider.weights(a)
        assert provider.bounded(w) and all(math.isfinite(v) for v in w.values())
        assert (w.terminal_y, w.terminal_psi, w.terminal_v) == (8, 6, 4)
    for name in provider.names:
        difference = getattr(provider.weights(0.501), name) - getattr(provider.weights(0.5), name)
        assert difference == pytest.approx(0.001 * (provider.high[name] - provider.low[name]))


@pytest.mark.parametrize(
    'name', ['straight', 'positive_curve', 'negative_curve', 'stop', 'reverse', 'yaw_wrap']
)
def test_pre_extension_solver_numerical_equivalence(solver, config, name):
    golden = json.loads((ROOT / 'tests/fixtures/nmpc_fixed_golden.json').read_text())['cases'][
        name
    ]
    state, horizon = case(name, config)
    _, provider = load_context_config(ROOT / 'configs/context_adaptive_nmpc.yaml')
    for w in [None, provider.weights(0.5)]:
        solver.reset('TEST')
        term = GoalPrecision(None, 'unrelated', 999, -1, 0)
        result = solver.solve(state, horizon, weights=w, goal_precision=term)
        assert result.success
        assert result.objective_value == pytest.approx(golden['objective'], rel=1e-7, abs=1e-8)
        np.testing.assert_allclose(result.predicted_states, golden['states'], atol=2e-6, rtol=1e-6)
        np.testing.assert_allclose(
            result.predicted_controls, golden['controls'], atol=2e-6, rtol=1e-6
        )
    assert solver._nx == 84 and len(solver._lb) == 124 and len(solver._lbg) == 104
    assert np.all(solver._lb[3:84:4] == config.v_min)
    assert np.all(solver._ub[3:84:4] == config.v_max)
    assert np.all(solver._ubg[84:] == config.delta_rate_max)


def test_actual_goal_cost_uses_both_coordinates_and_selected_node(solver, config, parking):
    p = parking.project(0.35, 0.0, frame_id='map', segment_id=3)
    h = reference_horizon(parking, p, config)
    f = context_features(parking, p, h, config, ContextConfig())
    term = GoalPrecision(parking.final_goal, h.trajectory_id, h.segment_id, f.goal_node, 0.7)
    solver.reset('TEST')
    previous = (0.0, 0.0)
    r = solver.solve([0.4, 0.1, 0.03, -0.2], h, previous, goal_precision=term)
    assert r.success
    w, base = NMPCWeights(), 0.0
    for i, u in enumerate(r.predicted_controls):
        e = tracking_errors(r.predicted_states[i], h.states[i])
        du = (u - (previous if i == 0 else r.predicted_controls[i - 1])) / config.dt
        base += (
            w.q_y * e.lateral**2
            + w.q_psi * e.yaw**2
            + w.q_v * e.velocity**2
            + w.q_a * u[0] ** 2
            + w.r_delta * u[1] ** 2
            + w.q_jerk * du[0] ** 2
            + w.q_steer_rate * du[1] ** 2
        )
    e = tracking_errors(r.predicted_states[-1], h.states[-1])
    base += w.terminal_y * e.lateral**2 + w.terminal_psi * e.yaw**2 + w.terminal_v * e.velocity**2
    x, y, yaw, v = r.predicted_states[f.goal_node]
    extra = 0.7 * (16 * (x * x + y * y) + 12 * yaw * yaw + 8 * v * v)
    assert extra > 0
    assert r.objective_value == pytest.approx(base + extra, rel=1e-8)
    bad = solver.solve(
        [0.4, 0.1, 0.03, -0.2], h, goal_precision=replace(term, trajectory_id='old')
    )
    assert not bad.success and bad.status == 'INVALID_REFERENCE'


def test_shared_runtime_fixed_shadow_and_goal_coordinates(config, parking, tmp_path):
    solver = KinematicNMPC(config)
    runtime = ContextRuntime(ROOT, tmp_path, solver, 'fixed', True)
    p = parking.project(0.35, 0.0, frame_id='map', segment_id=3)
    h = reference_horizon(parking, p, config)
    kwargs = runtime.prepare(parking, p, h, 1.0)
    assert kwargs == {}
    state = [0.35, 0.0, 0.0, -0.2]
    result = solver.solve(state, h)
    runtime.record(state, state, h, (0.0, 0.0), result, 1.0, 'FOLLOW')
    runtime.close()
    assert runtime.diagnostic['beta'] > 0.99
    assert (tmp_path / 'context.csv').read_text().count('SUCCESS') == 2


def test_horizon_entry_is_continuous_despite_near_goal_distance():
    f = features(final_goal_valid=True, final_segment=True, goal_in_horizon=True,
                 distance_to_final_goal=.4, goal_node=20)
    assert settled(f).beta == 0
    assert 0 < settled(replace(f, goal_horizon_margin_s=.001)).beta < .00002
    assert settled(replace(f, goal_horizon_margin_s=.5)).beta == 1


def test_already_clamped_goal_uses_first_controllable_hold_node(parking, config, solver):
    p = parking.project(0., 0., frame_id='map', segment_id=3)
    h = reference_horizon(parking, p, config)
    f = context_features(parking, p, h, config, ContextConfig())
    assert f.goal_node == 1 and all(p.is_final_goal for p in h.points)
    solver.reset('TEST')
    term = GoalPrecision(parking.final_goal, h.trajectory_id, h.segment_id, f.goal_node, 1.)
    assert solver.solve([0., 0., 0., 0.], h, goal_precision=term).success


def test_shadow_and_storage_delay_do_not_block_control(config, parking, tmp_path, monkeypatch):
    import threading
    import time

    from project_support.nmpc.context_runtime import ContextEvidence

    entered, release = threading.Event(), threading.Event()
    original = ContextEvidence.write_item

    def delayed(self, item):
        entered.set()
        assert release.wait(2.)
        return original(self, item)

    monkeypatch.setattr(ContextEvidence, 'write_item', delayed)
    solver = KinematicNMPC(config)
    runtime = ContextRuntime(ROOT, tmp_path, solver, 'fixed', True)
    p = parking.project(.25, 0., frame_id='map', segment_id=3)
    h = reference_horizon(parking, p, config)
    state = [.25, 0., 0., -.2]
    result = solver.solve(state, h)
    try:
        runtime.prepare(parking, p, h, 1.)
        started = time.monotonic()
        runtime.record(state, state, h, (0., 0.), result, 1., 'FOLLOW')
        assert time.monotonic() - started < .03
        assert entered.wait(1.)
        # A new valid snapshot can be prepared while the evidence worker is blocked.
        runtime.prepare(parking, p, h, 1.1)
    finally:
        release.set()
        runtime.close()
    assert (tmp_path / 'context.csv').read_text().count('SUCCESS') == 2


def test_shadow_failure_is_preserved_and_propagates(config, parking, tmp_path, monkeypatch):
    from project_support.nmpc.data import SolverResult

    solver = KinematicNMPC(config)
    runtime = ContextRuntime(ROOT, tmp_path, solver, 'fixed', True)
    monkeypatch.setattr(runtime.shadow, 'solve',
                        lambda *args, **kwargs: SolverResult(False, 'INFEASIBLE'))
    p = parking.project(.25, 0., frame_id='map', segment_id=3)
    h = reference_horizon(parking, p, config)
    state = [.25, 0., 0., -.2]
    result = solver.solve(state, h)
    runtime.prepare(parking, p, h, 1.)
    runtime.record(state, state, h, (0., 0.), result, 1., 'FOLLOW')
    with pytest.raises(RuntimeError, match='SHADOW_SOLVER_INFEASIBLE'):
        runtime.close()
    assert 'INFEASIBLE' in (tmp_path / 'context.csv').read_text()
