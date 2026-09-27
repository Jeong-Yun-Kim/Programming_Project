"""Check CLI/launch defaults reach road completion without changing raw goals."""
import importlib.util
import math
from pathlib import Path
import runpy
import sys
from types import SimpleNamespace
from unittest.mock import Mock, patch

import pytest

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / 'ros2_ws/src/project_support'))
pytest.importorskip('rclpy')
pytest.importorskip('autoware_adapi_v1_msgs')
from autoware_planning_msgs.msg import LaneletRoute
from launch import LaunchContext
from launch.actions import DeclareLaunchArgument
from nav_msgs.msg import Odometry
from project_support.baseline_manager import BaselineManager, pose_message
from project_support.scenarios import load_scenario


def configured_manager(parameters):
    node = object.__new__(BaselineManager)
    node.declare_parameter = lambda key, default: parameters.setdefault(key, default)
    node.get_parameter = lambda key: SimpleNamespace(value=parameters[key])
    for name in ('create_subscription', 'create_client', 'create_publisher',
                 'create_timer', 'get_logger'):
        setattr(node, name, Mock())
    with patch('project_support.baseline_manager.Node.__init__', return_value=None), \
            patch('project_support.baseline_manager.Path'), \
            patch('project_support.baseline_manager.fcntl.flock'):
        BaselineManager.__init__(node)
    return node


@pytest.mark.parametrize('scenario_name', ['curve_01', 'straight_30m'])
@pytest.mark.parametrize('reuse', [False, True])
@pytest.mark.parametrize('overrides', [
    {}, {'goal_position_tolerance_m': 0.30}, {'goal_yaw_tolerance_deg': 3.0},
    {'goal_speed_tolerance_mps': 0.10},
    {'goal_position_tolerance_m': 0.4, 'goal_yaw_tolerance_deg': 4.0,
     'goal_speed_tolerance_mps': 0.12, 'goal_hold_s': 2.0},
])
def test_cli_launch_and_manager_resolve_only_explicit_overrides(
        monkeypatch, tmp_path, scenario_name, reuse, overrides):
    class CapturedLaunch(Exception):
        pass

    def capture(command, **kwargs):
        raise CapturedLaunch(command)

    argv = ['run_experiment.py', '--scenario', scenario_name, '--runs', '2',
            '--results-dir', str(tmp_path)]
    if reuse:
        argv.append('--reuse-session')
    for key, value in overrides.items():
        argv.extend(['--' + key.replace('_', '-'), str(value)])
    monkeypatch.setattr(sys, 'argv', argv)
    monkeypatch.setenv('ROS_LOG_DIR', str(tmp_path / 'ros_logs'))
    monkeypatch.setattr('subprocess.Popen', capture)
    with pytest.raises(CapturedLaunch) as captured:
        runpy.run_path(str(ROOT / 'scripts/run_experiment.py'), run_name='__main__')
    command = captured.value.args[0]
    context = LaunchContext()
    context.launch_configurations.update(arg.split(':=', 1) for arg in command[4:])
    for key in ('goal_position_tolerance_m', 'goal_yaw_tolerance_deg', 'goal_speed_tolerance_mps'):
        assert (key in context.launch_configurations) == (key in overrides)
    spec = importlib.util.spec_from_file_location(
        'experiment_launch', ROOT / 'ros2_ws/src/project_support/launch' / command[3])
    launch_module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(launch_module)
    for entity in launch_module.generate_launch_description().entities:
        if isinstance(entity, DeclareLaunchArgument):
            entity.execute(context)
    parameters = {key: float(context.launch_configurations[key]) for key in (
        'goal_position_tolerance_m', 'goal_yaw_tolerance_deg', 'goal_speed_tolerance_mps', 'goal_hold_s')}
    parameters.update(scenario=scenario_name, scenarios_file=str(ROOT / 'configs/scenarios.yaml'))
    node = configured_manager(parameters)
    scenario = load_scenario(parameters['scenarios_file'], scenario_name)
    expected = dict(
        position_m=overrides.get('goal_position_tolerance_m', scenario['goal_position_tolerance_m']),
        yaw_rad=math.radians(overrides['goal_yaw_tolerance_deg']) if 'goal_yaw_tolerance_deg' in overrides
        else scenario['goal_yaw_tolerance_rad'],
        speed_mps=overrides.get('goal_speed_tolerance_mps', scenario['stopped_speed_mps']),
        hold_s=overrides.get('goal_hold_s', 1.0))
    assert node.thresholds() == pytest.approx(expected)
    if overrides:
        return
    # Reproduce the stopped car that previously remained DRIVING at 0.307 m / 5 deg.
    node.state = 'DRIVING'
    node.engage_ros = 10.0
    node.route = LaneletRoute()
    node.accepted_route_uuid = bytes(node.route.uuid.uuid)
    node.completion_target = dict(node.goal, source='accepted_route_goal')
    node.finish = Mock()
    node.command_engage = Mock()
    for nanos in (0, 200000000, 400000000, 600000000, 800000000, 1000000000):
        sample = Odometry()
        sample.header.stamp.sec = 10 + nanos // 1000000000
        sample.header.stamp.nanosec = nanos % 1000000000
        sample.pose.pose = pose_message(dict(
            node.goal, x=node.goal['x'] + 0.307, yaw=node.goal['yaw'] + math.radians(5.0)))
        sample.twist.twist.linear.x = 0.14
        node.ros_time = lambda: 10.0 + nanos / 1e9
        node.on_odometry(sample)
        node.step()
        if nanos < 1000000000:
            node.finish.assert_not_called()
    node.finish.assert_called_once_with(True, 'goal_reached')
    assert node.goal == scenario['goal_pose']
