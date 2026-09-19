"""Regression checks for frozen routes, numerical evaluation and failed runs."""
import csv
import importlib.util
import json
from pathlib import Path
import sys

import numpy as np
import pytest
import yaml

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / 'ros2_ws/src/project_support'))
from project_support.scenarios import load_scenario, reserve_run, safe_name

spec = importlib.util.spec_from_file_location('analyze', ROOT / 'scripts/analyze_experiment.py')
analyze = importlib.util.module_from_spec(spec)
spec.loader.exec_module(analyze)


def test_original_straight_goal_and_curve_topology():
    carla = pytest.importorskip('carla')
    config = ROOT / 'configs/scenarios.yaml'
    straight = load_scenario(config, 'straight_30m')
    assert straight['goal_pose'] == dict(x=-194.731781, y=95.187126, z=0.0, yaw=3.1400863694)
    curve = load_scenario(config, 'curve_01')
    assert curve['start_pose'] == straight['start_pose']
    assert 70 <= curve['route_length_m'] <= 120
    assert curve['cumulative_heading_change_deg'] >= 45
    xodr = Path.home() / 'carla/CarlaUE4/Content/Carla/Maps/OpenDrive/Town05.xodr'
    if not xodr.exists():
        pytest.skip('Installed Town05 OpenDRIVE unavailable')
    road_map = carla.Map('Town05', xodr.read_text())
    previous = None
    for p in curve['reference_path']:
        waypoint = road_map.get_waypoint_xodr(p['road_id'], p['lane_id'], p['s'])
        assert waypoint is not None and waypoint.lane_type == carla.LaneType.Driving
        assert abs(waypoint.transform.location.x-p['x']) < 0.01
        assert abs(waypoint.transform.location.y+p['y']) < 0.01
        if previous:
            assert any(w.road_id == waypoint.road_id and w.lane_id == waypoint.lane_id
                       and w.transform.location.distance(waypoint.transform.location) < 0.01
                       for w in previous.next(2.0))
        previous = waypoint


def test_reservations_never_overwrite_and_names_cannot_escape(tmp_path):
    first, stream = reserve_run(tmp_path)
    stream.write('original')
    stream.close()
    second, stream = reserve_run(tmp_path)
    stream.close()
    assert first.name == 'run_001.csv' and second.name == 'run_002.csv'
    assert first.read_text() == 'original'
    with pytest.raises(ValueError):
        safe_name('../escape')


def test_spike_filter_preserves_input_and_constant_acceleration():
    raw = np.ones(200)
    raw[100] = 5000
    filtered = analyze.filter_acceleration(raw)
    assert raw[100] == 5000
    np.testing.assert_allclose(filtered, 1.0)
    np.testing.assert_allclose(analyze.derivative(filtered, .05), 0.0, atol=1e-10)


def test_acceleration_ramp_jerk_and_no_gap_interpolation():
    t = np.arange(200)*.05
    filtered = analyze.filter_acceleration(2*t)
    jerk = analyze.derivative(filtered, .05)
    np.testing.assert_allclose(jerk[10:-10], 2., atol=1e-10)
    sampled = analyze.resample(np.array([0., .1, 2., 2.1]), np.ones(4), np.array([.05, 1., 2.05]))
    assert sampled[0] == 1 and np.isnan(sampled[1]) and sampled[2] == 1


def write_run(tmp_path, name, status, count):
    path = tmp_path / f'{name}.csv'
    keys = ['elapsed_s', 'x_m', 'y_m', 'reference_x_m', 'reference_y_m',
            'longitudinal_velocity_mps', 'velocity_error_mps', 'cross_track_error_m',
            'yaw_error_rad', 'steering_tire_angle_rad', 'acceleration_x_mps2',
            'goal_distance_m', 'goal_yaw_error_rad']
    with path.open('w') as stream:
        writer = csv.DictWriter(stream, fieldnames=keys)
        writer.writeheader()
        for i in range(count):
            writer.writerow(dict(zip(keys, [i*.05, i*.1, 0., i*.1, 0., 2., 1., .5, .1, .1, 1., 0., 0.])))
    path.with_suffix('.json').write_text(json.dumps(dict(status=status, reason='test_fixture')))
    return path


def test_failed_and_empty_runs_are_explicit_in_aggregates(tmp_path):
    good = analyze.load_run(write_run(tmp_path, 'run_001', 'success', 100))
    failed = analyze.load_run(write_run(tmp_path, 'run_002', 'failed', 100))
    empty = analyze.load_run(write_run(tmp_path, 'run_003', 'failed', 0))
    assert good['metrics']['actual_distance_m'] == pytest.approx(9.9)
    assert good['metrics']['velocity_rmse_mps'] == pytest.approx(1.)
    assert good['metrics']['cte_rmse_m'] == pytest.approx(.5)
    assert math_is_nan(failed['metrics']['completion_time_s'])
    analyze.write_summary([good, failed, empty], tmp_path)
    with (tmp_path/'summary.csv').open() as stream:
        rows = list(csv.DictReader(stream))
    assert len(rows) == 7
    assert rows[3]['success'] == str(1/3)
    assert float(rows[5]['velocity_rmse_mps']) == 2  # failed run included
    assert float(rows[6]['velocity_rmse_mps']) == 1  # empty run explicit
    assert empty['metrics']['success'] == 0


def math_is_nan(value):
    return np.isnan(value)


def test_legacy_csv_never_assumed_success_without_metadata(tmp_path):
    path = write_run(tmp_path, 'legacy', 'success', 50)
    path.with_suffix('.json').unlink()
    run = analyze.load_run(path)
    assert run['metrics']['status'] == 'unknown'
    assert run['metrics']['success'] == 0
