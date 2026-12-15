"""Road active stop hold: zero forward horizon at measured standstill, GREEN release."""
import csv
from dataclasses import fields
import json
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
from project_support.nmpc.data import ReferenceHorizon  # noqa: E402,I100
from project_support.nmpc.road_control import (  # noqa: E402,I100
    command_from_solution, RoadCommand, RoadStopHold, STOP_HOLD_STANDSTILL_MPS,
    zero_forward_horizon,
)
from project_support.reference_trajectory import ReferencePoint  # noqa: E402,I100

FULL = ROOT / 'results/nmpc_active/FULL'
RED_CROSSING = FULL / '20261215T015455_136646Z'
PARKED_1212 = FULL / '20261212T075001_332053Z'


@pytest.fixture(scope='module')
def config():
    return load_config(ROOT / 'configs/nmpc_shadow.yaml', ROOT / 'configs/carla.yaml')[0]


def horizon(speeds, direction=1):
    return NS(points=tuple(
        ReferencePoint(t=i * .1, x=float(i), y=0., yaw=0., v_ref=direction * v, curvature=0.,
                       direction=direction, segment_id=0, is_stop=v == 0)
        for i, v in enumerate(speeds)))


STOP = horizon([0.] * 21)
GREEN = horizon([0.] + [.05 * i for i in range(1, 21)])


def solver_command(a=.3, delta=.01, velocity=0.):
    return RoadCommand(1., velocity, a, delta, 3., .1)


def test_zero_forward_horizon_requires_every_forward_node_stopped():
    assert zero_forward_horizon(STOP)
    assert not zero_forward_horizon(GREEN)
    assert not zero_forward_horizon(horizon([0.] * 20 + [.01]))
    assert not zero_forward_horizon(horizon([.5] + [0.] * 20))
    assert not zero_forward_horizon(horizon([0.] * 21, direction=-1))  # reverse never admitted
    assert not zero_forward_horizon(NS(points=()))


@pytest.mark.parametrize('speed', [STOP_HOLD_STANDSTILL_MPS, .3, 1.25, -.06, math.nan, math.inf])
def test_admission_requires_measured_standstill(config, speed):
    hold, command = RoadStopHold(), solver_command(a=-.4)
    published, event = hold.apply(command, STOP, speed, config, (-.4, .01))
    assert published is command and event is None and not hold.active


@pytest.mark.parametrize('speed', [0., .0036, -.0299, .049, -.049])
def test_hold_replaces_only_longitudinal_output(config, speed):
    hold, previous = RoadStopHold(), (.2, .005)
    command = solver_command(a=.2995, delta=.012, velocity=0.)
    published, event = hold.apply(command, STOP, speed, config, previous)
    assert event == 'ADMIT' and hold.active
    assert published.velocity == 0. and published.acceleration == config.a_min
    assert published.jerk == pytest.approx((config.a_min - previous[0]) / config.dt)
    assert published.steering == command.steering
    assert published.steering_rate == command.steering_rate
    assert published.stamp == command.stamp


@pytest.mark.parametrize('a', np.linspace(-1., 1., 9))
def test_hold_never_reduces_braking_of_a_validated_solution(config, a):
    hold = RoadStopHold()
    published, _ = hold.apply(solver_command(a=float(a)), STOP, 0., config, (0., 0.))
    assert published.acceleration <= a + config.acceptable_violation
    assert published.acceleration >= config.a_min  # existing NMPC bound, not relaxed


def test_latched_through_rollback_until_first_moving_horizon(config):
    hold, previous = RoadStopHold(), (0., 0.)
    assert hold.apply(solver_command(), STOP, .0036, config, previous)[1] == 'ADMIT'
    # Recorded rebound/creep speeds after the stop stay held while the planner stops.
    for speed in (-.0024, -.0299, -.0332, .0166, .06, .3):
        published, event = hold.apply(solver_command(a=.33), STOP, speed, config, previous)
        assert event is None and published.acceleration == config.a_min
    command = solver_command(a=.05, velocity=.05)
    published, event = hold.apply(command, GREEN, 0., config, previous)
    assert event == 'RELEASE' and published is command and not hold.active
    assert (hold.admissions, hold.releases, hold.held_commands) == (1, 1, 7)
    # Re-admission at a later stop again needs measured standstill.
    assert hold.apply(solver_command(a=-.4), STOP, .3, config, previous)[1] is None
    assert hold.apply(solver_command(), STOP, 0., config, previous)[1] == 'ADMIT'
    hold.reset()
    assert not hold.active


def test_hold_follows_validation_and_cannot_mask_solver_rejection(config):
    from project_support.nmpc.data import SolverResult
    with pytest.raises(ValueError, match='SOLVER_INFEASIBLE'):
        command_from_solution(SolverResult(False, 'INFEASIBLE'), config, (0., 0.), solved_at=1.,
                              now=1., solution_trajectory_id='r', trajectory_id='r',
                              reference_velocity=0.)


def test_road_solver_zero_horizon_rollback_maps_to_hold(config):
    """Unchanged solver: v0 < 0 with a zero forward horizon forces a0 >= -v0/dt > 0."""
    from project_support.nmpc.solver import KinematicNMPC
    solver = KinematicNMPC(config)
    points = horizon([0.] * 21).points
    points = tuple(ReferencePoint(t=p.t, x=0., y=0., yaw=0., v_ref=0., curvature=0., direction=1,
                                  segment_id=0, is_stop=True) for p in points)
    ref = ReferenceHorizon('stop', 0, np.array([(p.x, p.y, p.yaw, p.v_ref) for p in points]),
                           points)
    state, previous = (0., 0., 0., -.03), (0., 0.)
    result = solver.solve(state, ref, previous)
    assert result.success
    assert result.first_acceleration >= .03 / config.dt - 1e-4
    command = command_from_solution(result, config, previous, solved_at=1., now=1.,
                                    solution_trajectory_id='stop', trajectory_id='stop',
                                    reference_velocity=0.)
    published, event = RoadStopHold().apply(command, ref, state[3], config, previous)
    assert event == 'ADMIT'
    assert published.acceleration == config.a_min and published.velocity == 0.
    assert published.steering == command.steering


def recorded(directory):
    if not (directory / 'control.csv').is_file():
        pytest.skip('ignored live evidence not present: ' + directory.name)
    rows = [r for r in csv.DictReader((directory / 'control.csv').open()) if r['published'] == 'True']
    samples = {}
    for line in (directory / 'context_horizons.jsonl').read_text().splitlines():
        sample = json.loads(line)
        samples[round(sample['sim_time'], 4)] = sample
    return rows, samples


def replay(directory, config):
    rows, samples = recorded(directory)
    hold, cycles = RoadStopHold(), []
    for r in rows:
        t = round(float(r['sim_time']), 4)
        points = tuple(ReferencePoint(**p) for p in samples[t]['reference'])
        command = RoadCommand(t, float(r['command_velocity']), float(r['nmpc_a']),
                              float(r['nmpc_delta']), 0., 0.)
        out, event = hold.apply(command, NS(points=points), float(r['v']), config,
                                (float(r['applied_a']), float(r['applied_delta'])))
        cycles.append(dict(t=t, v=float(r['v']), event=event, held=hold.active,
                           zero=zero_forward_horizon(NS(points=points)), a=float(r['nmpc_a']),
                           published=out.acceleration, signal=r['signal_phase'],
                           margin=float(r['distance_to_stop_line'] or 'nan')))
    return cycles


def test_replay_red_crossing_run_is_admitted_at_first_red_standstill(config):
    cycles = replay(RED_CROSSING, config)
    events = [(c['event'], c['t']) for c in cycles if c['event']]
    assert events == [('ADMIT', 59.55)]
    admit = next(c for c in cycles if c['event'])
    assert admit['signal'] == 'Red' and admit['margin'] > .9 and abs(admit['v']) < .05
    assert all(c['published'] == c['a'] for c in cycles if c['t'] < 59.55)
    # The 20 cycles of the 12/15 stop replay (t >= 60, zero horizon, v < -1 mm/s).
    negative = [c for c in cycles if c['t'] >= 60 and c['zero'] and c['v'] < -.001]
    assert len(negative) == 20 and all(c['held'] for c in negative)
    assert all(c['published'] == config.a_min for c in cycles if c['t'] >= 59.55)
    assert sum(c['a'] > 0 for c in cycles if c['held']) == 47


def test_replay_1212_parked_run_releases_on_green_moving_horizon(config):
    cycles = replay(PARKED_1212, config)
    events = [(c['event'], c['t'], c['signal']) for c in cycles if c['event']]
    assert events[:2] == [('ADMIT', 59.5, 'Red'), ('RELEASE', 62.4, 'Green')]
    release = next(i for i, c in enumerate(cycles) if c['event'] == 'RELEASE')
    assert not cycles[release]['zero'] and all(c['zero'] for c in cycles[release - 5:release])
    assert not cycles[0]['held']  # takeover horizon moves; never a hold


def test_replay_negative_speed_solver_outputs_are_held(config):
    rows, samples = recorded(RED_CROSSING)
    from project_support.nmpc.solver import KinematicNMPC
    from project_support.nmpc.weights import NMPCWeights
    contexts = {round(float(r['sim_time']), 4): r
                for r in csv.DictReader((RED_CROSSING / 'context.csv').open())}
    published = {round(float(r['sim_time']), 4) for r in rows}
    fixed = load_config(ROOT / 'configs/nmpc_shadow.yaml', ROOT / 'configs/carla.yaml')[1]
    solver, outcomes = KinematicNMPC(config, fixed), []
    for t, sample in samples.items():
        context = contexts[t]
        state = tuple(float(context[k]) for k in ('x', 'y', 'yaw', 'v'))
        points = tuple(ReferencePoint(**p) for p in sample['reference'])
        if t < 60 or t not in published or not zero_forward_horizon(NS(points=points)) \
                or state[3] >= -.001:
            continue
        ref = ReferenceHorizon(sample['trajectory_id'], sample['segment_id'],
                               np.asarray(sample['model_reference']), points)
        previous = (float(context['previous_a']), float(context['previous_delta']))
        weights = NMPCWeights(**{f.name: float(context['actual_' + f.name]) for f in fields(fixed)})
        solver.reset('INDEPENDENT_SNAPSHOT')
        result = solver.solve(state, ref, previous, timestamp=t, weights=weights)
        command = command_from_solution(result, config, previous, solved_at=1., now=1.,
                                        solution_trajectory_id=ref.trajectory_id,
                                        trajectory_id=ref.trajectory_id, reference_velocity=0.)
        hold = RoadStopHold()
        hold.active = True  # latched since 59.55 s in the recorded sequence
        out, _ = hold.apply(command, ref, state[3], config, previous)
        outcomes.append((command.acceleration, out.acceleration, out.velocity))
    assert len(outcomes) == 20
    assert all(.19 < a < .34 for a, _, _ in outcomes)
    assert all(out == config.a_min and v == 0. for _, out, v in outcomes)


def trajectory(speeds, spacing=1.):
    return NS(header=NS(frame_id='map', stamp=NS(sec=0, nanosec=0)), points=[
        NS(pose=NS(position=NS(x=i * spacing, y=0.), orientation=NS(x=0., y=0., z=0., w=1.)),
           longitudinal_velocity_mps=v, time_from_start=NS(sec=0, nanosec=0))
        for i, v in enumerate(speeds)])


def test_active_node_publishes_hold_then_solver_output_after_green(tmp_path, monkeypatch):
    rclpy = pytest.importorskip('rclpy')
    from project_support.nmpc_active_node import NMPCActiveNode
    monkeypatch.setenv('ROS_DOMAIN_ID', '196')
    rclpy.init()
    try:
        nodes = {}
        for mode in ('nmpc_active', 'nmpc_shadow'):
            folder = tmp_path / mode
            folder.mkdir()
            node = nodes[mode] = NMPCActiveNode(ROOT, folder, mode=mode)
            node.timer.cancel()
            node.phase = 'ROAD_DRIVING'
        active, sent = nodes['nmpc_active'], []
        active.command_pub = NS(publish=sent.append)
        active.ownership = NS(event=lambda *a, **k: None, report={'conflict_count': 0})
        active.acquired = active.engaged = active.started = True
        active.owner_status = {'owner': 'NMPC', 'failed': None}
        monkeypatch.setattr(active, 'graph_ok', lambda: True)
        stop, green = trajectory([0.] * 30), trajectory([.25 + .05 * i for i in range(30)])

        def cycle(node, message, speed, applied):
            zero = NS(sec=0, nanosec=0)
            node.engage_receipt = time.monotonic()
            node.receive('state', zero, np.array([2., 0., 0., speed]))
            node.receive('reference', zero, message)
            node.receive('applied', zero, list(applied))
            count = len(sent)
            node.cycle()
            row = node.rows[-1]
            assert node.failure is None, row
            return row, sent[count:]

        row, msgs = cycle(active, stop, -.03, (.21, 0.))
        assert row['nmpc_a'] > .29 and row['stop_hold'] and row['stop_hold_event'] == 'ADMIT'
        assert len(msgs) == 1 and msgs[0].longitudinal.acceleration == pytest.approx(-1.)
        assert msgs[0].longitudinal.velocity == 0. and row['command_acceleration'] == -1.
        row, msgs = cycle(active, stop, .06, (-1., 0.))
        assert row['stop_hold'] and row['stop_hold_event'] is None
        assert msgs[0].longitudinal.acceleration == pytest.approx(-1.)
        row, msgs = cycle(active, green, 0., (-1., 0.))
        assert not row['stop_hold'] and row['stop_hold_event'] == 'RELEASE'
        assert msgs[0].longitudinal.acceleration == pytest.approx(row['nmpc_a'])
        assert msgs[0].longitudinal.velocity > 0
        row, msgs = cycle(active, stop, .3, (row['nmpc_a'], 0.))
        assert not row['stop_hold']  # a moving vehicle at a new stop stays with the solver
        assert msgs[0].longitudinal.acceleration == pytest.approx(row['nmpc_a'])
        shadow = nodes['nmpc_shadow']
        shadow.receive('applied', NS(sec=0, nanosec=0), [0., 0.])
        shadow.receive('state', NS(sec=0, nanosec=0), np.array([2., 0., 0., -.03]))
        shadow.receive('reference', NS(sec=0, nanosec=0), stop)
        shadow.cycle()
        assert shadow.rows[-1]['nmpc_a'] > .29 and 'stop_hold' not in shadow.rows[-1]
        assert shadow.stop_hold.admissions == 0 and shadow.command_pub is None
        report = active.close_evidence()
        assert report['stop_hold'] == dict(admissions=1, releases=1, held_publications=2)
        shadow.close_evidence()
        for node in nodes.values():
            node.destroy_node()
    finally:
        rclpy.shutdown()
