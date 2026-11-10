"""Road command mapping and exclusive ownership safety regressions."""
from dataclasses import replace
import math
from pathlib import Path
import sys
from types import SimpleNamespace

import numpy as np
import pytest

ROOT = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(ROOT / 'ros2_ws/src/project_support'), str(ROOT / 'scripts')]
from project_support.nmpc.config import load_config
from project_support.nmpc.data import SolverResult
from project_support.nmpc.road_control import (
    command_from_solution, populate_control, road_authorized,
)


@pytest.fixture
def config():
    return load_config(ROOT / 'configs/nmpc_shadow.yaml', ROOT / 'configs/carla.yaml')[0]


def solution(config, a=.2, delta=.01):
    x = np.zeros((21, 4))
    x[:, 3] = 1. + np.arange(21) * config.dt * a
    u = np.tile([a, delta], (20, 1))
    return SolverResult(True, 'SUCCESS', first_acceleration=a, first_steering=delta,
                        predicted_states=x, predicted_controls=u, max_constraint_violation=0.)


def adapt(result, config, previous=(0., 0.), **kwargs):
    args = dict(solved_at=1., now=1.01, solution_trajectory_id='road', trajectory_id='road', reference_velocity=2.)
    args.update(kwargs)
    return command_from_solution(result, config, previous, **args)


@pytest.mark.parametrize('a,delta', [(0., 0.), (.5, .05), (-.5, -.05), (1., .05), (-1., -.05)])
def test_mapping_units_and_timestamp(config, a, delta):
    from autoware_control_msgs.msg import Control
    from builtin_interfaces.msg import Time
    previous = (a, delta)
    result = solution(config, a, delta)
    # Negative acceleration cases start high enough to remain forward over 2 s.
    result.predicted_states[:, 3] += 3
    command = adapt(result, config, previous)
    stamp = Time(sec=42, nanosec=123456)
    msg = populate_control(Control(), command, stamp)
    assert msg.stamp == msg.lateral.stamp == msg.longitudinal.stamp == stamp
    assert msg.longitudinal.acceleration == pytest.approx(a)
    assert msg.lateral.steering_tire_angle == pytest.approx(delta)
    assert msg.longitudinal.velocity == pytest.approx(2.)
    assert msg.longitudinal.jerk == 0
    assert msg.lateral.steering_tire_rotation_rate == 0
    assert msg.longitudinal.is_defined_acceleration and msg.longitudinal.is_defined_jerk
    assert msg.lateral.is_defined_steering_tire_rotation_rate


def test_start_intent_uses_reference_even_if_prediction_stays_stopped(config):
    result = solution(config, 0., 0.)
    result.predicted_states[:, 3] = 0.
    command = adapt(result, config, reference_velocity=.25)
    assert command.velocity == .25 and command.acceleration == 0.
    assert adapt(result, config, reference_velocity=0.).velocity == 0.


def test_previous_is_actual_forwarded_command(config):
    command = adapt(solution(config), config, (.1, .02))
    assert command.jerk == pytest.approx(1.)
    assert command.steering_rate == pytest.approx(-.1)


@pytest.mark.parametrize('change,error', [
    ({'now': 1.2}, 'STALE_SOLUTION'), ({'now': .9}, 'STALE_SOLUTION'),
    ({'now': math.nan}, 'STALE_SOLUTION'), ({'trajectory_id': 'new'}, 'TRAJECTORY_MISMATCH'),
])
def test_solution_lease_rejects(config, change, error):
    with pytest.raises(ValueError, match=error):
        adapt(solution(config), config, **change)


@pytest.mark.parametrize('status', ['INFEASIBLE', 'MAX_ITERATIONS', 'SOLVER_TIMEOUT', 'NUMERICAL_FAILURE'])
def test_failure_rejected(config, status):
    with pytest.raises(ValueError, match=status):
        adapt(SolverResult(False, status), config)


@pytest.mark.parametrize('kind', ['acceleration', 'steering', 'velocity', 'rate', 'violation', 'nan', 'inf', 'shape'])
def test_no_silent_clipping(config, kind):
    result = solution(config)
    if kind == 'acceleration':
        result.predicted_controls[5, 0] = 1.1
    elif kind == 'steering':
        result.predicted_controls[5, 1] = .71
    elif kind == 'velocity':
        result.predicted_states[5, 3] = -.1
    elif kind == 'rate':
        result.predicted_controls[5, 1] = .1
    elif kind == 'violation':
        result = replace(result, max_constraint_violation=.01)
    elif kind in ('nan', 'inf'):
        result.predicted_states[0, 1] = float(kind)
    else:
        result = replace(result, predicted_controls=result.predicted_controls[:-1])
    with pytest.raises(ValueError):
        adapt(result, config)


@pytest.mark.parametrize('mode', ['stock', 'nmpc_shadow', 'nmpc_active'])
@pytest.mark.parametrize('phase', ['ROAD_DRIVING', 'WAIT_STOP', 'PARKING', 'PARKED'])
def test_mode_phase_ownership(mode, phase):
    assert road_authorized(mode, True, True, phase, False, False) == (
        mode == 'nmpc_active' and phase == 'ROAD_DRIVING')


@pytest.mark.parametrize('index', [1, 2, 4, 5])
def test_authority_gates(index):
    values = ['nmpc_active', True, True, 'ROAD_DRIVING', False, False]
    values[index] = not values[index]
    assert not road_authorized(*values)


def test_runtime_no_publisher_in_stock_shadow_and_parking(tmp_path, monkeypatch):
    import rclpy
    from std_msgs.msg import String
    from project_support.nmpc_active_node import NMPCActiveNode
    from project_support.nmpc.road_control import NMPC_TOPIC
    monkeypatch.setenv('ROS_DOMAIN_ID', '197')
    rclpy.init()
    try:
        for mode in ('stock', 'nmpc_shadow', 'nmpc_active'):
            folder = tmp_path / mode
            folder.mkdir()
            node = NMPCActiveNode(ROOT, folder, mode=mode)
            node.timer.cancel()
            assert node.command_pub is None
            fake = SimpleNamespace(event=lambda *a, **k: None, select=lambda _:None)
            if mode != 'nmpc_active':
                with pytest.raises(RuntimeError):
                    node.acquire(fake)
            else:
                node.acquire(fake)
                assert node.command_pub.topic_name == NMPC_TOPIC
                node.on_phase(String(data='PARKING'))
                assert node.released and node.command_pub is None
                assert all(p.topic_name != NMPC_TOPIC for p in node.publishers)
            node.close_evidence()
            node.destroy_node()
    finally:
        rclpy.shutdown()


def test_independent_router_selection_expiry_and_parking(monkeypatch):
    import rclpy
    import time
    from autoware_control_msgs.msg import Control
    from autoware_vehicle_msgs.msg import Engage
    from nav_msgs.msg import Odometry
    from std_msgs.msg import String
    from std_srvs.srv import SetBool
    from project_support.nmpc_road_gate import RoadCommandGate
    monkeypatch.setenv('ROS_DOMAIN_ID', '196')
    rclpy.init()
    node = RoadCommandGate()
    node.timer.cancel()
    emitted = []
    monkeypatch.setattr(node.pub, 'publish', emitted.append)
    try:
        node.state(Odometry())
        node.engage(Engage(engage=False))
        node.parking(String(data='ROAD_DRIVING'))
        msg = Control()
        node.command(msg, False)
        assert len(emitted) == 1
        node.command(msg, True)
        assert len(emitted) == 1
        assert node.select(SetBool.Request(data=True), SetBool.Response()).success
        node.command(msg, False)
        assert len(emitted) == 1
        node.command(msg, True)
        assert len(emitted) == 2
        node.engage(Engage(engage=True))
        assert not node.select(SetBool.Request(data=False), SetBool.Response()).success
        node.command_time = node.engaged_since = time.monotonic() - 1
        node.watchdog()
        assert node.failed == 'COMMAND_LEASE_EXPIRED'
        node.command(msg, True)
        assert len(emitted) == 2
        node.engage(Engage(engage=False))
        assert node.select(SetBool.Request(data=True), SetBool.Response()).success
        node.parking(String(data='PARKING'))
        node.command(msg, True)
        node.command(msg, False)
        assert len(emitted) == 2
    finally:
        node.destroy_node()
        rclpy.shutdown()


def test_static_launch_changes_only_ownership_and_watchdog(tmp_path):
    import xml.etree.ElementTree as ET
    from project_support.nmpc.launch_config import nmpc_ready_control_launch
    from ament_index_python.packages import get_package_share_directory
    path = Path(get_package_share_directory('autoware_carla_interface')) / 'launch/autoware_carla_interface.launch.xml'
    original = ET.parse(path)
    modified = ET.parse(nmpc_ready_control_launch(path))
    stock = next(n for n in modified.iter('composable_node') if n.get('name') == 'trajectory_follower')
    r = next(n for n in stock.findall('remap') if n.get('from') == '~/output/control_cmd')
    assert r.get('to') == '/project/nmpc/stock/control_cmd'
    r.set('to', '/trajectory_follower/control_cmd')
    selector = next(n for n in modified.iter('include') if 'external_cmd_selector.launch.py' in n.get('file', ''))
    selector.remove(next(n for n in selector.findall('arg') if n.get('name') == 'output/heartbeat'))
    gate = next(n for n in modified.iter('node') if n.get('name') == 'vehicle_cmd_gate')
    next(n for n in gate.findall('param') if n.get('name') == 'check_external_emergency_heartbeat').set('value', 'false')
    gate.remove(next(n for n in gate.findall('param') if n.get('name') == 'external_emergency_stop_heartbeat_timeout'))
    # Ignore whitespace, preserving every other element/attribute/child order.
    def shape(e):
        return e.tag, e.attrib, [shape(c) for c in e]
    assert shape(original.getroot()) == shape(modified.getroot())


def test_actuator_map_inverse_matches_installed_first_order_lag():
    import csv
    import yaml
    rows = list(csv.reader((ROOT / 'configs/nmpc_steering_map.csv').open()))
    angles = np.array(rows[0][1:], dtype=float)
    outputs = np.array([r[0] for r in rows[1:]], dtype=float)
    rates = np.array([r[1:] for r in rows[1:]], dtype=float)
    assert rates == pytest.approx((outputs[:, None] - angles[None, :]) / .2)
    cfg = yaml.safe_load((ROOT / 'configs/nmpc_actuator.yaml').read_text())['/**']['ros__parameters']
    assert cfg['steer_pid.kp'] == 1 and cfg['steer_pid.max_i'] == cfg['steer_pid.min_i'] == 0
    # Same FF-map inverse and existing P feedback as RawVehicleCommandConverter.
    measured = previous_target = 0.
    for target in [0., .03, .06, .04, 0., -.04, -.08, -.04, 0.]:
        rate = (target-previous_target)/.1
        ff = measured + .2*rate
        command = ff + cfg['steer_pid.kp']*(target-measured)
        assert abs(command) < 1
        measured += (command-measured)*(.1/(.2+.1))
        assert measured == pytest.approx(target, abs=1e-12)
        previous_target = target


def test_converter_restores_original_when_active_process_exited(tmp_path):
    from types import SimpleNamespace
    from project_support.nmpc.actuator import SteeringConverter
    events, starts = [], []
    owner = SimpleNamespace(stopped=lambda: None, event=lambda *a, **k: events.append(a))
    converter = SteeringConverter(owner, ROOT)
    converter.changed = True
    converter.original_args = ['/original/converter', '--ros-args']
    converter.original = {'convert_steer_cmd': False}
    converter.process = lambda **kwargs: None
    converter.start = lambda args, label: starts.append((args, label))
    converter.parameters = lambda: converter.original.copy()
    converter.restore()
    assert starts == [(converter.original_args, 'restored')]
    assert events == [('ACTUATOR_RESTORED',)]
    assert not converter.changed


@pytest.mark.parametrize('speed,invalid', [(math.nan, False), (math.inf, False), (0., True)])
def test_ownership_never_changes_on_invalid_stationary_state(tmp_path, speed, invalid):
    import time
    from project_support.nmpc.ownership import RoadOwnership
    node = SimpleNamespace(inputs={'state': dict(receipt=time.monotonic(), value=[0, 0, 0, speed], invalid=invalid)},
                           engaged=False, engage_receipt=time.monotonic(), phase='ROAD_DRIVING')
    owner = RoadOwnership(node, tmp_path, lambda _: None)
    with pytest.raises(RuntimeError, match='fresh stopped'):
        owner.stopped()


@pytest.mark.parametrize('color', ['Red', 'Yellow', 'Unknown'])
def test_crossing_requires_green_before_first_pass(color):
    from project_support.nmpc.road_control import observe_signal_crossing
    assert not observe_signal_crossing(False, .01, color)
    with pytest.raises(ValueError, match='NON_GREEN'):
        observe_signal_crossing(False, -.01, color)


def test_signal_restoration_after_green_pass_is_not_new_crossing():
    from project_support.nmpc.road_control import observe_signal_crossing
    crossed = observe_signal_crossing(False, -.01, 'Green')
    assert crossed
    assert observe_signal_crossing(crossed, -140., 'Red')
