"""Opt-in truth objects, reusing the successful signal/road stack unchanged."""
import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    root = LaunchConfiguration('project_root')
    return LaunchDescription([
        DeclareLaunchArgument('project_root', default_value=os.path.expanduser('~/Programming_Project')),
        DeclareLaunchArgument('carla_host', default_value='localhost'),
        DeclareLaunchArgument('carla_port', default_value='2000'),
        DeclareLaunchArgument('rviz', default_value='false'),
        # Same 0.05 s physics step; allow planning wall time with 4 truth actors.
        DeclareLaunchArgument('carla_wall_step_s', default_value='0.10'),
        IncludeLaunchDescription(PythonLaunchDescriptionSource(os.path.join(
            get_package_share_directory('project_support'), 'launch', 'full_mission_signal.launch.py')),
            launch_arguments=dict(project_root=root, publish_dummy_objects='false',
                carla_wall_step_s=LaunchConfiguration('carla_wall_step_s'),
                carla_host=LaunchConfiguration('carla_host'), carla_port=LaunchConfiguration('carla_port'),
                rviz=LaunchConfiguration('rviz'),
                sensor_mapping_file=PathJoinSubstitution([root, 'configs', 'parking_sensor_mapping.yaml'])).items()),
        Node(package='project_support', executable='carla_ground_truth_objects', output='screen',
             parameters=[dict(use_sim_time=True, host=LaunchConfiguration('carla_host'),
                 port=ParameterValue(LaunchConfiguration('carla_port'), value_type=int))]),
    ])
