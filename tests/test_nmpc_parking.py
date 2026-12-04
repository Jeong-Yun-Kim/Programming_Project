"""Parking reference, signed reverse, supervisor authority and failure guards."""

import math
from pathlib import Path
import sys
import time
from types import SimpleNamespace as NS

import numpy as np
import pytest

ROOT = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(ROOT / 'ros2_ws/src/project_support'), str(ROOT / 'scripts')]
from project_support.nmpc.config import load_config  # noqa: E402,I100
from project_support.nmpc.data import SolverResult  # noqa: E402
from project_support.nmpc.model import step  # noqa: E402
from project_support.nmpc.parking import (  # noqa: E402
    bicycle_steering,
    inner_wheel_steering,
    ParkingActuatorMap,
    ParkingNMPC,
    ParkingProposal,
)
from project_support.nmpc.parking_gate import ParkingEnvelope, ParkingLeaseGate  # noqa: E402
from project_support.nmpc.reference import reference_horizon  # noqa: E402
from project_support.nmpc.solver import KinematicNMPC  # noqa: E402
from project_support.parking_control import ParkingFollower  # noqa: E402
from project_support.hybrid_astar_parking import Vehicle  # noqa: E402,I100
from project_support.reference_adapters import parking_reference  # noqa: E402
from project_support.reference_trajectory import FinalGoal  # noqa: E402


@pytest.fixture
def reference():
    path = [
        [0.0, 0.0, 0.0, 1],
        [1.0, 0.0, 0.0, 1],
        [2.0, 0.0, 0.0, 1],
        [1.0, 0.0, 0.0, -1],
        [0.0, 0.0, 0.0, -1],
    ]
    return parking_reference(
        path, trajectory_id='parking-test', final_goal=FinalGoal('goal', 0, 0, 0)
    )


@pytest.fixture(scope='module')
def solver():
    config, weights, _ = load_config(
        ROOT / 'configs/nmpc_shadow.yaml', ROOT / 'configs/carla.yaml'
    )
    return KinematicNMPC(config, weights)


@pytest.mark.parametrize('sid,direction,x', [(0, 1, 1.0), (1, -1, 1.0)])
def test_signed_segment_reference_and_solution(reference, solver, sid, direction, x):
    controller = ParkingNMPC(solver, reference)
    result, horizon, _ = controller.solve(
        (x, 0, 0, direction * 0.3),
        (0, 0),
        segment_id=sid,
        actual_gear=direction,
        phase='FOLLOW',
        owned=True,
        sim_time=10.0,
        wall_time=20.0,
        state_age=0.0,
        reference_age=0.0,
    )
    assert result.success
    assert horizon.states.shape == (21, 4)
    assert result.predicted_controls.shape == (20, 2)
    assert all(p.segment_id == sid and p.direction == direction for p in horizon.points)
    assert np.all(horizon.states[:, 3] * direction >= 0)
    assert np.all(result.predicted_states[1:, 3] * direction >= -1e-6)
    assert np.all(horizon.states[:, 2] == 0)  # Physical yaw, including reverse.


@pytest.mark.parametrize('v', [-0.5, 0.5])
def test_reverse_steering_physical_yaw(v):
    predicted = step(np.array([0, 0, 0.2, v]), np.array([0, 0.2]), 0.1, 2.8605)
    assert (predicted[2] - 0.2) * v > 0
    assert predicted[3] == v


def test_cusp_horizon_terminal_stop_without_next_segment(reference, solver):
    p = reference.project(1.99, 0, frame_id='map', segment_id=0)
    horizon = reference_horizon(reference, p, solver.config)
    assert horizon.points[-1].is_cusp and horizon.points[-1].is_stop
    assert horizon.points[-1].v_ref == 0
    assert not any(p.is_final_goal or p.segment_id != 0 or p.v_ref < 0 for p in horizon.points)


def test_actual_final_goal_terminal(reference, solver):
    p = reference.project(0.01, 0, frame_id='map', segment_id=1)
    horizon = reference_horizon(reference, p, solver.config)
    assert horizon.points[-1].is_final_goal
    assert horizon.points[-1].v_ref == 0
    assert horizon.points[-1].yaw == 0


@pytest.mark.parametrize(
    'change',
    [
        {'gear': -1},
        {'segment_id': 1},
        {'owned': False},
        {'phase': 'BRAKE'},
        {'phase': 'SHIFT'},
        {'mode': 'parking_follower'},
        {'mode': 'nmpc_parking_shadow'},
        {'now': 10.2},
        {'wall': 20.2},
        {'wall': 19.9},
    ],
)
def test_command_lease_and_authority_block_motion(change):
    proposal = ParkingProposal(0, 1, 10.0, 20.0, 0.2, 0.1)
    kwargs = {
        'now': 10.05,
        'wall': 20.05,
        'segment_id': 0,
        'gear': 1,
        'phase': 'FOLLOW',
        'owned': True,
        'mode': 'nmpc_parking_active',
    }
    assert proposal.valid(**kwargs)
    kwargs.update(change)
    assert not proposal.valid(**kwargs)


@pytest.mark.parametrize(
    'change,reason',
    [
        ({'state_age': 0.51}, 'STALE_PARKING_STATE'),
        ({'reference_age': 0.51}, 'STALE_PARKING_REFERENCE'),
        ({'actual_gear': -1}, 'GEAR_MISMATCH'),
        ({'owned': False}, 'OWNERSHIP_INACTIVE'),
    ],
)
def test_invalid_inputs_latch_and_invalidate(reference, solver, change, reason):
    controller = ParkingNMPC(solver, reference, 'nmpc_parking_active')
    kwargs = {
        'segment_id': 0,
        'actual_gear': 1,
        'phase': 'FOLLOW',
        'owned': True,
        'sim_time': 10.0,
        'wall_time': 20.0,
        'state_age': 0.0,
        'reference_age': 0.0,
    }
    kwargs.update(change)
    with pytest.raises(RuntimeError, match=reason):
        controller.solve((0.5, 0, 0, 0.3), (0, 0), **kwargs)
    assert controller.proposal is None
    assert controller.failure


def test_segment_gear_cusp_and_ownership_reset(reference, solver):
    controller = ParkingNMPC(solver, reference)
    kwargs = {
        'segment_id': 0,
        'actual_gear': 1,
        'phase': 'FOLLOW',
        'owned': True,
        'sim_time': 10.0,
        'wall_time': 20.0,
        'state_age': 0.0,
        'reference_age': 0.0,
    }
    first, _, _ = controller.solve((1, 0, 0, 0.3), (0, 0), **kwargs)
    kwargs['sim_time'] += 0.1
    second, _, _ = controller.solve((1.03, 0, 0, 0.3), (0, 0), **kwargs)
    assert not first.warm_start_used and second.warm_start_used
    kwargs.update(segment_id=1, actual_gear=-1, sim_time=10.2)
    third, _, _ = controller.solve((1.9, 0, 0, -0.3), (0, 0), **kwargs)
    assert not third.warm_start_used
    assert 'PARKING' in third.warm_start_reset_reason


def test_solver_failure_never_proposes(reference, solver, monkeypatch):
    monkeypatch.setattr(solver, 'solve', lambda *a, **k: SolverResult(False, 'INFEASIBLE'))
    controller = ParkingNMPC(solver, reference, 'nmpc_parking_active')
    with pytest.raises(RuntimeError, match='SOLVER_INFEASIBLE'):
        controller.solve(
            (0.5, 0, 0, 0.3),
            (0, 0),
            segment_id=0,
            actual_gear=1,
            phase='FOLLOW',
            owned=True,
            sim_time=10.0,
            wall_time=20.0,
            state_age=0.0,
            reference_age=0.0,
        )
    assert controller.proposal is None


def test_projection_failure_does_not_reuse_previous_solve_diagnostics(reference, solver):
    controller = ParkingNMPC(solver, reference)
    kwargs = {
        'segment_id': 0,
        'actual_gear': 1,
        'phase': 'FOLLOW',
        'owned': True,
        'sim_time': 10.0,
        'wall_time': 20.0,
        'state_age': 0.0,
        'reference_age': 0.0,
    }
    controller.solve((0.5, 0, 0, 0.3), (0, 0), **kwargs)
    assert controller.last_result.success
    kwargs['sim_time'] += 0.1
    with pytest.raises(RuntimeError, match='corridor'):
        controller.solve((0.5, 1.0, 0, 0.3), (0, 0), **kwargs)
    assert controller.last_result is None
    assert controller.last_horizon is None
    assert controller.proposal is None


def test_supervisor_holds_stop_then_measured_gear_confirmation():
    follower = ParkingFollower([[0, 0, 0, -1], [-2, 0, 0, -1]], Vehicle(), 1.0)
    for t in (0.0, 0.1, 0.2, 0.31):
        command = follower.command([0, 0, 0], 0.0, 1, t)
        assert command[0] == 0 and command[1] == 1 and command[3] == 1
    command = follower.command([0, 0, 0], 0.0, 1, 0.4)
    assert command[3] == -1 and command[1] == 1
    for t in (0.5, 0.6, 0.71):
        command = follower.command([0, 0, 0], 0.0, -1, t)
        assert command[0] == 0 and command[1] == 1
    assert follower.phase == 'FOLLOW'


def gate_fixture():
    gate = ParkingLeaseGate()
    gate.invalidate((0, 1, 'FOLLOW', 'path1'))
    gate.offer(ParkingEnvelope((0.2, 0.0, 0.1, 1), 0, 1, 'FOLLOW', 'path1', 10.0, 10.0))
    return gate


@pytest.mark.parametrize(
    'change,reason',
    [
        ({'actual_gear': -1}, 'GEAR_MISMATCH'),
        ({'owned': False}, 'INACTIVE'),
        ({'exclusive': False}, 'OWNERSHIP_CONFLICT'),
        ({'now': 10.16}, 'COMMAND_EXPIRED'),
        ({'state_wall': 9.0}, 'STALE_STATE'),
    ],
)
def test_independent_gate_brakes_on_fault(change, reason):
    gate = gate_fixture()
    kwargs = {
        'now': 10.05,
        'actual_gear': 1,
        'speed': 0.2,
        'state_wall': 10.0,
        'owned': True,
        'exclusive': True,
    }
    assert gate.output(**kwargs)[1] == 'APPLIED'
    kwargs.update(change)
    command, status = gate.output(**kwargs)
    assert command[0] == 0 and command[1] == 1
    assert status == reason


def test_segment_invalidation_removes_previous_command_immediately():
    gate = gate_fixture()
    gate.invalidate((1, 1, 'BRAKE', 'path1'))
    command, status = gate.output(
        10.05, actual_gear=1, speed=0.02, state_wall=10.0, owned=True, exclusive=True
    )
    assert command[0] == 0 and command[1] == 1 and status == 'INVALIDATED'


def test_supervisor_cannot_leak_nmpc_movement_at_cusp():
    gate = ParkingLeaseGate()
    gate.invalidate((1, -1, 'SHIFT', 'path1'))
    gate.offer(ParkingEnvelope((0.2, 0.0, 0.1, -1), 1, -1, 'SHIFT', 'path1', 10.0, 10.0))
    command, status = gate.output(
        10.05, actual_gear=-1, speed=0.0, state_wall=10.0, owned=True, exclusive=True
    )
    assert command[0] == 0 and command[1] == 1 and status == 'SUPERVISOR_HOLD_VIOLATION'


def test_handoff_blocks_when_road_publication_still_present():
    gate = gate_fixture()
    command, status = gate.output(
        10.05, actual_gear=1, speed=0.0, state_wall=10.0, owned=True, exclusive=False
    )
    assert command[0] == 0 and command[1] == 1 and status == 'OWNERSHIP_CONFLICT'


def test_lease_publisher_brakes_while_solver_thread_is_stalled(tmp_path):
    from nmpc_parking_lease import LeasePublisher

    messages = []
    node = NS(
        count_publishers=lambda _: 0,
        get_publishers_info_by_topic=lambda _: [NS(node_name='parking')],
        get_name=lambda: 'parking',
    )
    owner = NS(
        node=node, owned=True, Command=NS, pub=NS(publish=lambda msg: messages.append(msg.data))
    )
    lease = LeasePublisher(owner, tmp_path)
    try:
        lease.observe(
            segment_id=0,
            phase='FOLLOW',
            reference_id='path',
            actual_gear=1,
            speed=0.3,
            wall=time.monotonic(),
        )
        lease.send([0.2, 0.0, 0.0, 1], nmpc_input=(0.4, 0.1))
        time.sleep(0.07)
        assert lease.previous_input() == (0.4, 0.1)
        time.sleep(0.17)  # Simulated blocked solver; independent publisher runs.
        assert any(m[0] == 0.2 for m in messages)
        assert messages[-1][0] == 0 and messages[-1][1] == 1
        assert lease.fault == 'COMMAND_EXPIRED'
        assert lease.previous_input() is None
    finally:
        lease.close()


@pytest.mark.parametrize('stage,status', [('shadow', 'FAILED'), ('active_segment0', 'PASS')])
def test_takeover_requires_current_predecessor_proof(tmp_path, stage, status):
    import yaml
    from nmpc_parking_validation import require_prerequisite, source_identity

    proof = tmp_path / 'proof.yaml'
    proof.write_text(
        yaml.safe_dump(
            {'stage': stage, 'status': status, 'source_identity': source_identity(ROOT)}
        )
    )
    with pytest.raises(RuntimeError, match='predecessor'):
        require_prerequisite(ROOT, 0, proof)


def test_full_mission_requires_full_parking_pass(tmp_path):
    import yaml
    from nmpc_parking_validation import require_prerequisite, source_identity

    proof = tmp_path / 'proof.yaml'
    proof.write_text(
        yaml.safe_dump(
            {
                'stage': 'active_segment012',
                'status': 'PASS',
                'source_identity': source_identity(ROOT),
            }
        )
    )
    with pytest.raises(RuntimeError, match='active_full'):
        require_prerequisite(ROOT, 3, proof, full_mission=True)


@pytest.mark.parametrize('gear', [-1, 1])
def test_actuator_uses_existing_table_interpolation_and_signed_effort(tmp_path, gear):
    accel = tmp_path / 'accel.csv'
    brake = tmp_path / 'brake.csv'
    accel.write_text('test,0,1\n0,0,-.2\n.5,1,.8\n')
    brake.write_text('test,0,1\n0,0,-.2\n.5,-1,-1.2\n')
    actuator = ParkingActuatorMap(accel, brake, 1.0, 2.8605, 1.6)
    forward_effort = ParkingProposal(0, gear, 0, 0, gear * 0.4, 0.2)
    command = actuator.command(forward_effort, gear * 0.5)
    expected_steer = -inner_wheel_steering(0.2, 2.8605, 1.6)
    assert command == pytest.approx([0.25, 0.0, expected_steer, gear])
    brake_effort = ParkingProposal(0, gear, 0, 0, -gear * 0.6, 0.2)
    assert actuator.command(brake_effort, gear * 0.5) == pytest.approx(
        [0.0, 0.25, expected_steer, gear]
    )


@pytest.mark.parametrize('delta', [-0.9, -0.7, -0.2, 0.2, 0.7, 0.9])
def test_bicycle_input_is_ackermann_center_not_inner_wheel(delta):
    wheelbase, track = 2.8605, 1.6
    radius = wheelbase / math.tan(delta)
    left = math.atan(wheelbase / (radius - track / 2))
    right = math.atan(wheelbase / (radius + track / 2))
    assert bicycle_steering(left, right) == pytest.approx(delta)
    assert abs(inner_wheel_steering(delta, wheelbase, track)) == pytest.approx(
        max(abs(left), abs(right))
    )
    if abs(delta) >= 0.7:
        assert max(abs(left), abs(right)) > 0.77
    # This must remain a measurement conversion, including values above bounds.
    if abs(delta) > 0.7:
        assert abs(bicycle_steering(left, right)) > 0.7


def test_bicycle_straight_measurement():
    assert bicycle_steering(0.0, 0.0) == 0.0


@pytest.mark.parametrize('direction', [-1, 1])
def test_existing_axle_conversion_recovers_common_model_without_yaw_change(direction):
    from project_support.hybrid_astar_parking import HybridAStar
    from project_support.nmpc.parking_coordinates import model_state

    vehicle = Vehicle(rear_offset=1.3886)
    planner = HybridAStar(NS(vehicle=vehicle))
    rear = np.array([2.0, 3.0, 0.4, direction * 0.6])
    next_rear = step(rear, (direction * 0.1, 0.4), 0.1, vehicle.wheelbase)
    origin = planner.origin(rear[:3], direction)
    next_origin = planner.origin(next_rear[:3], direction)
    actual = model_state((*origin[:3], rear[3]), planner.axle)
    future = model_state((*next_origin[:3], next_rear[3]), planner.axle)
    assert actual == pytest.approx(rear)
    assert future == pytest.approx(step(actual, (direction * 0.1, 0.4), 0.1, vehicle.wheelbase))
    assert actual[2:] == pytest.approx(rear[2:])


def test_private_model_horizon_preserves_source_contract_and_goal(reference, solver):
    from project_support.hybrid_astar_parking import HybridAStar
    from project_support.nmpc.parking_coordinates import model_horizon

    planner = HybridAStar(NS(vehicle=Vehicle(rear_offset=1.3886)))
    projection = reference.project(0.01, 0, frame_id='map', segment_id=1)
    source = reference_horizon(reference, projection, solver.config)
    before = source.states.copy()
    model = model_horizon(source, planner.axle)
    assert np.array_equal(source.states, before)
    assert model.states[:, 0] == pytest.approx(before[:, 0] - 1.3886)
    assert model.states[:, 2:] == pytest.approx(before[:, 2:])
    assert len(model.points) == 21
    assert model.points[-1].is_final_goal and model.points[-1].v_ref == 0
    assert all(p.segment_id == 1 and p.direction == -1 for p in model.points)
    assert reference.reference_point == 'carla_actor_origin'


@pytest.mark.parametrize('sid,direction', [(0, 1), (1, -1)])
def test_parking_boundary_converts_both_inputs_and_inverts_predictions(
    reference, solver, monkeypatch, sid, direction
):
    from project_support.hybrid_astar_parking import HybridAStar
    from project_support.nmpc.parking_coordinates import actor_predictions

    planner = HybridAStar(NS(vehicle=Vehicle()))
    controller = ParkingNMPC(solver, reference, to_axle=planner.axle)
    original_points = reference.points
    body_state = np.array([1.0, 0.1, 0.12, direction * 0.3])
    captured = []
    original_solve = solver.solve

    def capture(state, horizon, *args, **kwargs):
        captured.append((np.array(state), horizon))
        return original_solve(state, horizon, *args, **kwargs)

    monkeypatch.setattr(solver, 'solve', capture)
    result, public_horizon, projection = controller.solve(
        body_state,
        (0, 0),
        segment_id=sid,
        actual_gear=direction,
        phase='FOLLOW',
        owned=True,
        sim_time=10,
        wall_time=20,
        state_age=0,
        reference_age=0,
    )
    assert result.success
    sent_state, sent_horizon = captured[0]
    assert sent_state[:3] == pytest.approx(planner.axle(body_state))
    assert sent_state[2:] == pytest.approx(body_state[2:])
    assert projection.cross_track_distance == pytest.approx(0.1)
    assert sent_horizon.states[:, 2:] == pytest.approx(public_horizon.states[:, 2:])
    assert sent_horizon.states[0, :3] == pytest.approx(planner.axle(public_horizon.states[0]))
    inverse = actor_predictions(result.predicted_states, planner.origin, direction)
    assert inverse[0] == pytest.approx(body_state)
    assert np.array_equal(inverse[:, 2:], result.predicted_states[:, 2:])
    assert np.allclose(
        inverse, actor_predictions(result.predicted_states, planner.origin, -direction)
    )
    assert reference.points is original_points


def test_rear_boundary_preserves_actor_corridor_threshold(reference, solver):
    from project_support.hybrid_astar_parking import HybridAStar

    planner = HybridAStar(NS(vehicle=Vehicle()))
    controller = ParkingNMPC(solver, reference, to_axle=planner.axle)
    with pytest.raises(RuntimeError, match='corridor'):
        controller.solve(
            (1, 0.601, 0.1, -0.3),
            (0, 0),
            segment_id=1,
            actual_gear=-1,
            phase='FOLLOW',
            owned=True,
            sim_time=10,
            wall_time=20,
            state_age=0,
            reference_age=0,
        )
    assert controller.last_result is None
    assert controller.proposal is None


def test_fresh_state_refreshes_wall_aged_command_even_before_next_sim_period(
    reference, tmp_path, monkeypatch
):
    import nmpc_parking_runtime as runtime_module
    from project_support.hybrid_astar_parking import HybridAStar

    clock = [20.0]
    monkeypatch.setattr(runtime_module.time, 'monotonic', lambda: clock[0])
    monkeypatch.setattr(
        runtime_module,
        'ParkingActuatorMap',
        lambda *args: NS(command=lambda proposal, speed: [0.1, 0, 0, proposal.gear]),
    )
    planner = HybridAStar(NS(vehicle=Vehicle()))
    runtime = runtime_module.ParkingRuntime(
        ROOT, tmp_path, 'nmpc_parking_active', reference, 1.22, 1.59, planner
    )
    follower = NS(segment=0, phase='FOLLOW', target_signed_speed_mps=0.3)
    kwargs = {
        'state': (0.5, 0, 0, 0.3),
        'previous_input': (0, 0),
        'actual_gear': 1,
        'follower': follower,
        'supervisor_command': [0.1, 0, 0, 1],
        'previous_phase': 'FOLLOW',
        'previous_segment': 0,
        'sim_time': 10,
        'state_wall': 20,
        'owned': True,
        'tire_angles': (0, 0),
        'applied_command_input': None,
        'measured_planar_rates': (0.3, 0, 0),
    }
    try:
        runtime.update(**kwargs)
        old = runtime.consumer.proposal
        clock[0] += 0.151
        kwargs.update(sim_time=10.05, state_wall=clock[0])
        runtime.update(**kwargs)
        fresh = runtime.consumer.proposal
        assert fresh is not old and fresh.stamp == 10.05
        assert fresh.lease_s == old.lease_s == 0.15
        assert len(runtime.rows) == 2
        assert runtime.rows[-1]['wall_clock_refresh']
        assert runtime.actual_publications == 2
    finally:
        runtime.close()


@pytest.mark.parametrize('apply_on_tick', [True, False])
def test_barrier_visibility_waits_for_existing_owner_and_retains_ray_checks(
    monkeypatch, apply_on_tick
):
    import run_parking

    clock = [10.0]
    visible = {1: True, 2: False}
    pending = {}
    ticks = []

    def enable(ids, state):
        pending.update({i: state for i in ids})

    def wait(timeout):
        ticks.append(timeout)
        clock[0] += timeout
        if apply_on_tick and len(ticks) % 2 == 0:
            visible.update(pending)
            pending.clear()

    world = NS(
        get_environment_objects=lambda _: [NS(id=1), NS(id=2)],
        enable_environment_objects=enable,
        wait_for_tick=wait,
    )  # No world.tick/control API exists on this visualization/survey helper.
    monkeypatch.setattr(run_parking.time, 'monotonic', lambda: clock[0])
    monkeypatch.setattr(run_parking, 'barrier_ray', lambda world, carla, obj: visible[obj.id])
    barriers = run_parking.Barriers(world, NS(CityObjectLabel=NS(Any=0)), {1, 2})
    if not apply_on_tick:
        with pytest.raises(RuntimeError, match='Barrier open verification failed'):
            barriers.open()
        assert visible == {1: True, 2: False}
        assert barriers.changed
    else:
        barriers.open()
        assert visible == {1: False, 2: False}
        barriers.restore()
        assert visible == {1: True, 2: False}
        assert not barriers.changed
        assert len(ticks) == 4


def test_pre_solver_failure_analysis_keeps_original_cause(tmp_path):
    import yaml
    from nmpc_parking_validation import analyze

    (tmp_path / 'result.yaml').write_text(
        yaml.safe_dump(
            {
                'PARKING_DRIVE': 'FAILED',
                'error': 'Barrier open verification failed',
                'cleanup_errors': [],
            }
        )
    )
    report = analyze(ROOT, tmp_path, 'active_segment01')
    assert report['status'] == 'FAILED'
    assert report['error'] == 'Barrier open verification failed'


def test_storage_stall_cannot_hold_lease_state_lock(tmp_path, monkeypatch):
    import threading
    from nmpc_parking_lease import LeasePublisher
    from nmpc_parking_log import ParkingEvidence

    blocked, release = threading.Event(), threading.Event()
    original_write = ParkingEvidence.write_item

    def slow_write(self, item):
        blocked.set()
        assert release.wait(2)
        original_write(self, item)

    monkeypatch.setattr(ParkingEvidence, 'write_item', slow_write)
    messages = []
    node = NS(
        count_publishers=lambda _: 0,
        get_publishers_info_by_topic=lambda _: [NS(node_name='parking')],
        get_name=lambda: 'parking',
    )
    owner = NS(
        node=node, owned=True, Command=NS, pub=NS(publish=lambda msg: messages.append(msg.data))
    )
    lease = LeasePublisher(owner, tmp_path)

    def update():
        lease.observe(
            segment_id=0,
            phase='FOLLOW',
            reference_id='path',
            actual_gear=1,
            speed=0.3,
            wall=time.monotonic(),
        )
        lease.send([0.2, 0, 0, 1], nmpc_input=(0.4, 0.1))

    try:
        update()
        assert blocked.wait(1)
        for _ in range(5):
            update()
            time.sleep(0.035)
        assert not release.is_set()  # Storage remains blocked throughout.
        assert lease.fault is None
        assert sum(m[0] == 0.2 for m in messages) >= 5
    finally:
        release.set()
        lease.close()
    import csv

    rows = list(csv.DictReader((tmp_path / 'parking_publications.csv').open()))
    assert len(rows) >= 5
    assert all(r['status'] == 'APPLIED' for r in rows)


def test_evidence_queue_overflow_fails_without_silently_dropping(tmp_path, monkeypatch):
    import csv
    import threading
    from nmpc_parking_log import ParkingEvidence

    started, release = threading.Event(), threading.Event()
    original = ParkingEvidence.write_item

    def slow(self, item):
        started.set()
        assert release.wait(2)
        original(self, item)

    monkeypatch.setattr(ParkingEvidence, 'write_item', slow)
    log = ParkingEvidence(tmp_path, 'rows.csv', capacity=1)
    try:
        log.record(row={'sequence': 1})
        assert started.wait(1)
        log.record(row={'sequence': 2})
        with pytest.raises(RuntimeError, match='QUEUE_FULL'):
            log.record(row={'sequence': 3})
    finally:
        release.set()
        with pytest.raises(RuntimeError, match='QUEUE_FULL'):
            log.close()
    assert [r['sequence'] for r in csv.DictReader((tmp_path / 'rows.csv').open())] == ['1', '2']


def test_evidence_write_failure_is_latched_for_controller(tmp_path, monkeypatch):
    from nmpc_parking_log import ParkingEvidence

    def fail(*args):
        raise OSError('simulated storage failure')

    monkeypatch.setattr(ParkingEvidence, 'write_item', fail)
    log = ParkingEvidence(tmp_path, 'rows.csv')
    log.record(row={'sequence': 1})
    log.thread.join(timeout=1)
    with pytest.raises(RuntimeError, match='simulated storage failure'):
        log.check()
    with pytest.raises(RuntimeError, match='simulated storage failure'):
        log.close()


# Weight-mode admission: standalone parking stages drive fixed weights only; an
# adaptive parking request is admitted solely in the integrated active handoff
# with the current full-identity shadow PASS. Every check precedes CARLA import.
def standalone(monkeypatch, tmp_path, stage='shadow', **env):
    import run_nmpc_parking

    for key in ('NMPC_WEIGHT_MODE', 'NMPC_ADAPTIVE_SHADOW'):
        monkeypatch.delenv(key, raising=False)
    for key, value in env.items():
        monkeypatch.setenv(key, value)
    monkeypatch.setitem(sys.modules, 'carla', None)                  # CARLA import fails
    monkeypatch.setattr(run_nmpc_parking, 'ROOT', tmp_path)           # never touch results/
    launched = []

    def prepare(folder):
        import carla  # noqa: F401  # mirrors the real prepare() import

    def child(command, *, cwd, env, stdout, stderr):
        launched.append(env)
        return NS(returncode=0)

    monkeypatch.setattr(run_nmpc_parking.subprocess, 'run', child)
    monkeypatch.setattr(sys, 'argv', ['run_nmpc_parking.py', '--stage', stage])
    return run_nmpc_parking, prepare, launched


@pytest.mark.parametrize('env', [
    {'NMPC_WEIGHT_MODE': 'adaptive'},
    {'NMPC_WEIGHT_MODE': 'Adaptive'},
    {'NMPC_WEIGHT_MODE': ''},
    {'NMPC_ADAPTIVE_SHADOW': 'yes'},
    {'NMPC_WEIGHT_MODE': 'adaptive', 'NMPC_ADAPTIVE_SHADOW': '1'},
], ids=['adaptive', 'case', 'empty', 'shadow-flag', 'adaptive-shadow'])
def test_standalone_parking_rejects_non_fixed_request_before_carla(
        monkeypatch, tmp_path, capsys, env):
    runner, prepare, launched = standalone(monkeypatch, tmp_path, **env)
    monkeypatch.setattr(runner, 'prepare', lambda folder: pytest.fail('prepared the ego'))
    with pytest.raises(SystemExit) as rejected:
        runner.main()
    assert rejected.value.code == 2 and not launched
    assert not (tmp_path / 'results').exists()                        # no evidence created
    error = capsys.readouterr().err
    assert 'NMPC_' in error or 'fixed actual weights' in error


@pytest.mark.parametrize('env,shadow', [
    ({}, '0'), ({'NMPC_WEIGHT_MODE': 'fixed'}, '0'),
    ({'NMPC_WEIGHT_MODE': 'fixed', 'NMPC_ADAPTIVE_SHADOW': '1'}, '1'),
])
def test_standalone_parking_child_runs_pinned_fixed_weights(monkeypatch, tmp_path, env, shadow):
    runner, _, launched = standalone(monkeypatch, tmp_path, **env)
    monkeypatch.setattr(runner, 'prepare', lambda folder: None)
    assert runner.main() == 2                       # fake child wrote no parking evidence
    environment, = launched
    assert environment['NMPC_WEIGHT_MODE'] == 'fixed'
    assert environment['NMPC_ADAPTIVE_SHADOW'] == shadow


def parking_main(monkeypatch, argv, proof=None, **env):
    """Run run_parking.main() only through its pre-CARLA admission checks."""
    import run_context_adaptive_nmpc
    import run_parking

    for key in ('NMPC_WEIGHT_MODE', 'NMPC_ADAPTIVE_SHADOW'):
        monkeypatch.delenv(key, raising=False)
    for key, value in env.items():
        monkeypatch.setenv(key, value)
    calls = []

    def shadow(results, full_identity):
        calls.append(full_identity)
        if proof is None:
            raise RuntimeError('Current-source adaptive shadow Full Mission PASS is required')
        return proof

    monkeypatch.setattr(run_context_adaptive_nmpc, 'require_shadow_proof', shadow)
    monkeypatch.setitem(sys.modules, 'carla', None)
    monkeypatch.setattr(sys, 'argv', ['run_parking.py', *argv])
    return run_parking.main, calls


ACTIVE = ['--parking-controller-mode', 'nmpc_parking_active']


@pytest.mark.parametrize('argv', [
    ['drive', *ACTIVE],
    ['drive', '--parking-controller-mode', 'nmpc_parking_shadow'],
    ['handoff', '--parking-controller-mode', 'nmpc_parking_shadow'],
    ['plan', *ACTIVE],
], ids=['standalone-active', 'standalone-shadow', 'handoff-shadow-controller', 'plan'])
def test_parking_rejects_adaptive_outside_integrated_active_handoff(monkeypatch, capsys, argv):
    main, calls = parking_main(monkeypatch, argv, proof='unused', NMPC_WEIGHT_MODE='adaptive')
    with pytest.raises(SystemExit) as rejected:
        main()
    assert rejected.value.code == 2 and not calls
    assert 'integrated' in capsys.readouterr().err


def test_integrated_adaptive_handoff_requires_current_full_shadow_proof(monkeypatch, capsys):
    pytest.importorskip('ament_index_python', reason='source ROS 2 (ament index) first')
    from nmpc_source_identity import source_identity

    main, calls = parking_main(monkeypatch, ['handoff', *ACTIVE], NMPC_WEIGHT_MODE='adaptive')
    with pytest.raises(SystemExit) as rejected:
        main()
    assert rejected.value.code == 2 and 'shadow' in capsys.readouterr().err.lower()
    assert calls == [source_identity(ROOT, 'full')]
    # With the proof, admission passes and the existing prerequisite gate is next.
    main, calls = parking_main(monkeypatch, ['handoff', *ACTIVE], proof=Path('shadow.yaml'),
                               NMPC_WEIGHT_MODE='adaptive')
    with pytest.raises(RuntimeError, match='predecessor PASS'):
        main()
    assert calls == [source_identity(ROOT, 'full')]


@pytest.mark.parametrize('argv,env', [
    (['handoff', *ACTIVE], {'NMPC_WEIGHT_MODE': 'fixed'}),            # fixed handoff: no gate
    (['drive'], {'NMPC_WEIGHT_MODE': 'adaptive'}),                    # Stock follower unchanged
], ids=['fixed-handoff', 'stock-follower'])
def test_fixed_and_stock_parking_do_not_need_shadow_proof(monkeypatch, argv, env):
    main, calls = parking_main(monkeypatch, argv, **env)
    with pytest.raises((RuntimeError, ImportError)):                  # prerequisite or CARLA
        main()
    assert not calls
