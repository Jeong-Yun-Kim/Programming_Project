"""Attach the experiment manager/logger to an already running baseline stack."""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, EmitEvent, RegisterEventHandler
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    defaults = dict(
        use_sim_time='true', goal_mode='scenario', scenario='straight_30m', controller='stock',
        scenarios_file=os.path.join(get_package_share_directory('project_support'), 'config', 'scenarios.yaml'),
        results_dir=os.path.expanduser('~/Programming_Project/results'),
        goal_topic='/planning/mission_planning/goal', runs='1',
        carla_host='localhost', carla_port='2000', settle_s='3.0',
        preparation_timeout_s='90.0', run_timeout_s='120.0', shutdown_on_complete='false',
        steering_reset_tolerance_rad='0.03', steering_reset_timeout_s='5.0',
        # -1 leaves completion tolerances to the manager's scenario defaults.
        goal_position_tolerance_m='-1.0', goal_yaw_tolerance_deg='-1.0',
        goal_speed_tolerance_mps='-1.0', goal_hold_s='1.0', goal_brake_hold='false')
    args = [DeclareLaunchArgument(k, default_value=v) for k, v in defaults.items()]
    value = lambda name, kind: ParameterValue(LaunchConfiguration(name), value_type=kind)
    common = dict(use_sim_time=value('use_sim_time', bool), carla_host=value('carla_host', str),
                  carla_port=value('carla_port', int), controller_name=value('controller', str))
    logger = Node(package='project_support', executable='baseline_logger', name='baseline_logger',
                  output='screen', parameters=[common, dict(managed_run=True, output_dir=value('results_dir', str))])
    manager = Node(package='project_support', executable='baseline_manager', name='baseline_manager',
                   output='screen', parameters=[common, dict(
                       goal_mode=value('goal_mode', str), scenario=value('scenario', str),
                       scenarios_file=value('scenarios_file', str), goal_topic=value('goal_topic', str),
                       runs=value('runs', int), settle_s=value('settle_s', float),
                       preparation_timeout_s=value('preparation_timeout_s', float),
                       run_timeout_s=value('run_timeout_s', float),
                       steering_reset_tolerance_rad=value('steering_reset_tolerance_rad', float),
                       steering_reset_timeout_s=value('steering_reset_timeout_s', float),
                       goal_position_tolerance_m=value('goal_position_tolerance_m', float),
                       goal_yaw_tolerance_deg=value('goal_yaw_tolerance_deg', float),
                       goal_speed_tolerance_mps=value('goal_speed_tolerance_mps', float),
                       goal_hold_s=value('goal_hold_s', float),
                       goal_brake_hold=value('goal_brake_hold', bool),
                       exit_when_done=value('shutdown_on_complete', bool))])
    # Also shut down on an unexpected manager/logger crash; never leave an
    # experiment running without its lifecycle owner or data recorder.
    def shutdown_once(event, context):
        # During normal shutdown the second node also exits. A second Shutdown
        # event can tear down launch_ros's adapter twice on ROS Humble.
        if context.is_shutdown:
            return []
        return [EmitEvent(event=Shutdown(reason='Experiment manager/logger exited'))]

    handlers = [RegisterEventHandler(OnProcessExit(target_action=node, on_exit=shutdown_once))
                for node in (manager, logger)]
    return LaunchDescription(args + handlers + [logger, manager])
