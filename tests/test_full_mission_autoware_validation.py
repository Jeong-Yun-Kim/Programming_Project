"""No ROS server required: reject partial trajectories and preserve source poses."""
import sys
from pathlib import Path

import pytest
import yaml

sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'scripts'))
import validate_full_mission_autoware as validation


@pytest.fixture
def candidate():
    return yaml.safe_load((validation.BASE/'validation.yaml').read_text())['candidate']


def test_projection_interpolates_distance_along_segments():
    p=[dict(x=0,y=0),dict(x=10,y=0),dict(x=10,y=10)]
    value=validation.project(dict(x=12,y=4),p)
    assert value['s_m']==pytest.approx(14)
    assert value['distance_m']==pytest.approx(2)


def test_complete_candidate_matches_and_signal_distances(candidate):
    result=validation.metrics(candidate['reference_path'],candidate)
    assert result['complete_geometry_match']
    assert result['terminal_error_m']==0
    assert result['traffic_lights']['2413']['trajectory_s_from_start_m']==pytest.approx(95.033,abs=.005)
    assert result['traffic_lights']['2395']['trajectory_s_from_start_m']==pytest.approx(200.851,abs=.02)
    assert result['first_curve_end_to_2413_m']==pytest.approx(9.329,abs=.005)


def test_local_trajectory_or_reversed_path_does_not_verify_whole_mission(candidate):
    local=validation.metrics(candidate['reference_path'][:16],candidate)
    assert not local['complete_geometry_match']
    assert local['terminal_error_m']>100
    reverse=validation.metrics(list(reversed(candidate['reference_path'])),candidate)
    assert not reverse['complete_geometry_match']


def test_validation_scenario_uses_saved_spawn_and_approach_not_parking_goal(candidate):
    from project_support.scenarios import load_scenario
    scenario=load_scenario(validation.BASE/'autoware_validation_scenario.yaml','full_mission_01_validation')
    source=yaml.safe_load((validation.ROOT/'configs/generated/conditional/full_mission_01.yaml').read_text())['scenarios']['full_mission_01']
    assert scenario['start_pose']==source['start_pose']
    assert scenario['goal_pose']==candidate['parking']['approach_pose']
    assert scenario['goal_pose']!=candidate['parking']['goal_pose']
    for waypoint in scenario['waypoints']:
        assert any(all(abs(waypoint[k]-p[k])<1e-5 for k in ('x','y','z','yaw')) for p in candidate['reference_path'])
