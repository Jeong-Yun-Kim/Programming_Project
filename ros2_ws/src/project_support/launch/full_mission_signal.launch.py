"""Opt-in signal map and read-only bridge; no experiment or signal controller."""
import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction, SetEnvironmentVariable
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def main_planner_environment(context):
    overlay = LaunchConfiguration('main_planner_overlay').perform(context)
    if not overlay:
        return []
    # Run after all shell setup files, which otherwise prepend the underlay over
    # the overlay. Default signal/NPC/Stock launches retain their original env.
    import sys
    from pathlib import Path
    scripts = str(Path(LaunchConfiguration('project_root').perform(context))/'scripts')
    sys.path.insert(0, scripts)
    try:
        from main_mission_planner import planner_environment
        env = planner_environment(overlay, context.environment)
    finally:
        sys.path.remove(scripts)
    return [SetEnvironmentVariable(key, env[key]) for key in ('AMENT_PREFIX_PATH', 'LD_LIBRARY_PATH')]


def generate_launch_description():
    root = LaunchConfiguration('project_root')
    generated = PathJoinSubstitution([root, 'configs', 'generated'])
    return LaunchDescription([
        DeclareLaunchArgument('project_root', default_value=os.path.expanduser('~/Programming_Project')),
        DeclareLaunchArgument('signal_map_path', default_value=PathJoinSubstitution(
            [generated, 'traffic_signals', 'Town05'])),
        DeclareLaunchArgument('carla_host', default_value='localhost'),
        DeclareLaunchArgument('carla_port', default_value='2000'),
        DeclareLaunchArgument('rviz', default_value='true'),
        DeclareLaunchArgument('sensor_mapping_file', default_value=''),
        DeclareLaunchArgument('publish_dummy_objects', default_value='true'),
        DeclareLaunchArgument('carla_wall_step_s', default_value='0.05'),
        DeclareLaunchArgument('main_planner_overlay', default_value=''),
        DeclareLaunchArgument('nmpc_control_container', default_value='false'),
        OpaqueFunction(function=main_planner_environment),
        IncludeLaunchDescription(PythonLaunchDescriptionSource(os.path.join(
            get_package_share_directory('project_support'), 'launch', 'baseline.launch.py')),
            launch_arguments={
                'start_experiment': 'false', 'use_sim_time': 'true',
                'scenario': 'full_mission_01_validation',
                'scenarios_file': PathJoinSubstitution([generated, 'validation', 'candidate_0136_verified', 'autoware_validation_scenario.yaml']),
                'map_path': LaunchConfiguration('signal_map_path'),
                'carla_host': LaunchConfiguration('carla_host'),
                'carla_port': LaunchConfiguration('carla_port'),
                'rviz': LaunchConfiguration('rviz'),
                'sensor_mapping_file': LaunchConfiguration('sensor_mapping_file'),
                'publish_dummy_objects': LaunchConfiguration('publish_dummy_objects'),
                'carla_wall_step_s': LaunchConfiguration('carla_wall_step_s'),
                'nmpc_control_container': LaunchConfiguration('nmpc_control_container'),
            }.items()),
        Node(package='project_support', executable='carla_traffic_light_bridge', output='screen',
             parameters=[dict(use_sim_time=True,
                 mapping_file=PathJoinSubstitution([generated, 'traffic_signals', 'traffic_signal_mapping.yaml']),
                 host=LaunchConfiguration('carla_host'),
                 port=ParameterValue(LaunchConfiguration('carla_port'), value_type=int))]),
    ])
