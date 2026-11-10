"""Separate transport liveness from planning age without changing either limit."""
import json
import math
from pathlib import Path
import sys
from types import SimpleNamespace as NS

import pytest

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT/'scripts'))
sys.path.insert(0, str(ROOT/'ros2_ws/src/project_support'))
from main_mission_diagnostics import TRAJECTORY_TOPICS, trajectory_snapshot, stale_reasons


def trajectory(stamp=10.):
    return NS(header=NS(stamp=NS(sec=int(stamp), nanosec=round((stamp-int(stamp))*1e9))),
              points=[NS(pose=NS(position=NS(x=x, y=2., z=0.)), longitudinal_velocity_mps=v)
                      for x, v in [(0., 2.), (10., 0.)]])


@pytest.mark.parametrize('receipt,stamp,reasons', [
    (99.9, 9.9, []), (97., 7., ['receipt_age_s', 'header_age_s']),
    (99.9, 7., ['header_age_s']), (97., 9.9, ['receipt_age_s']),
    (98., 8., []),  # Original strict >2 boundary is unchanged.
])
def test_four_receipt_header_cases(receipt, stamp, reasons):
    row = trajectory_snapshot(trajectory(stamp), receipt, 10., 100., 1)
    assert stale_reasons(row) == reasons
    assert row['max_velocity_mps'] == 2.
    assert row['point_count'] == 2 and row['publisher_count'] == 1
    assert row['first_point']['x'] == 0. and row['last_point']['x'] == 10.


def test_continuous_delivery_does_not_make_old_planning_solution_new():
    old = trajectory(10.)
    assert stale_reasons(trajectory_snapshot(old, 100., 10., 100.)) == []
    # Same header is allowed briefly, but repeated receipt cannot extend its age.
    assert stale_reasons(trajectory_snapshot(old, 101., 11., 101.)) == []
    assert stale_reasons(trajectory_snapshot(old, 103., 13., 103.)) == ['header_age_s']
    assert stale_reasons(trajectory_snapshot(trajectory(13.), 103., 13., 103.)) == []


def test_clock_domains_pause_and_reset_are_independent():
    msg = trajectory(9.5)
    a = trajectory_snapshot(msg, 1_000_000., 10., 1_000_000.1)
    b = trajectory_snapshot(msg, 1_000_002., 10., 1_000_002.1)
    assert a['header_age_s'] == b['header_age_s'] == .5
    assert a['receipt_age_s'] == pytest.approx(b['receipt_age_s'])
    reset = trajectory_snapshot(msg, 1_000_002., 1., 1_000_002.1)
    assert reset['header_age_s'] == -8.5  # Never compare ROS stamps to Unix/CARLA/wall.
    assert reset['receipt_age_s'] == pytest.approx(.1)


@pytest.fixture
def monitor(tmp_path, monkeypatch):
    import main_mission_telemetry as module
    clock = dict(ros=10., wall=100.)
    monkeypatch.setattr(module.time, 'monotonic', lambda: clock['wall'])
    node = object.__new__(module.MainTelemetry)
    node.folder = tmp_path
    node.get_clock = lambda: NS(now=lambda: NS(nanoseconds=round(clock['ros']*1e9)))
    node.world = NS(get_snapshot=lambda: NS(timestamp=NS(elapsed_seconds=9999.)))
    node.collisions, node.last_inventory, node.last_sample = [], math.inf, 10.
    node.road_done, node.phase, node.engaged = False, 'ROAD_DRIVING', True
    node.ego = NS(get_velocity=lambda: NS(length=lambda: 1.))
    node.trajectories = {k: trajectory() for k in TRAJECTORY_TOPICS}
    node.received = {k: 100. for k in TRAJECTORY_TOPICS}
    node.route_uuid = 'current-route'
    node.smoother_status = dict(replacement_component_id=6, configured_max_vel=11.11, restored=False)
    node.trajectory_stale_diagnostics = None
    node.lights = {'2413': NS(get_state=lambda: 'Red'), '2395': NS(get_state=lambda: 'Green')}
    node.count_publishers = lambda _: 1
    node.get_node_names_and_namespaces = lambda: [('velocity_smoother', '/planning/scenario_planning')]
    node.get_publisher_names_and_types_by_node = lambda *_: [(TRAJECTORY_TOPICS['smoother_output'], [])]
    node.get_subscriber_names_and_types_by_node = lambda *_: [(TRAJECTORY_TOPICS['smoother_input'], [])]
    return node, clock


def test_fresh_stream_is_normal(monitor):
    node, _ = monitor
    node.sample()
    assert node.trajectory_stale_diagnostics is None


@pytest.mark.parametrize('failure', ['receipt', 'header', 'both', 'missing'])
def test_postarm_failure_persists_exact_sample_before_raise(monitor, failure):
    node, _ = monitor
    if failure in ('receipt', 'both'):
        node.received['planning'] = 97.
    if failure in ('header', 'both'):
        node.trajectories['planning'] = trajectory(7.)
    if failure == 'missing':
        del node.trajectories['planning']
    with pytest.raises(RuntimeError, match='planning trajectory|Planning trajectory stale'):
        node.sample()
    row = json.loads((node.folder/'trajectory_stale_diagnostics.json').read_text())
    assert row['route_uuid'] == 'current-route'
    assert row['engaged'] and row['ego_speed_mps'] == 1.
    assert row['signal_states'] == {'2413': 'Red', '2395': 'Green'}
    assert row['stages']['motion_velocity']['topic'].endswith('/lane_driving/trajectory')
    assert row['velocity_smoother']['lifecycle']['replacement_component_id'] == 6
    node.smoother_status['restored'] = True
    assert node.trajectory_stale_diagnostics['velocity_smoother']['lifecycle']['restored'] is False


def test_prearm_old_stream_waits_and_never_restamps_it(monitor):
    node, clock = monitor
    node.engaged = False
    node.trajectories['planning'] = trajectory(1.)
    node.received['planning'] = 1.
    node.sample()
    assert node.trajectory_stale_diagnostics is None
    assert node.trajectories['planning'].header.stamp.sec == 1
    # The signal startup suite independently requires a fresh route/trajectory
    # pair; engagement must not turn this old solution into a valid new one.
    node.engaged = True
    with pytest.raises(RuntimeError, match='Planning trajectory stale'):
        node.sample()


def test_postarm_receipt_loss_detected_even_if_ros_clock_pauses(monitor):
    node, clock = monitor
    clock['wall'] += 2.1
    with pytest.raises(RuntimeError, match='Planning trajectory stale'):
        node.sample()
    row = node.trajectory_stale_diagnostics
    assert row['stages']['planning']['header_age_s'] == 0.
    assert row['reasons'] == ['receipt_age_s']
