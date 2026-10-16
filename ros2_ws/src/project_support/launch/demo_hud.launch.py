"""Launch only the presentation viewer; never launch a simulation owner."""

from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    share = Path(get_package_share_directory('project_support'))
    return LaunchDescription([
        DeclareLaunchArgument(
            'project_root',
            default_value=str(
                Path.home() /
                'Programming_Project')),
        DeclareLaunchArgument('config_file', default_value=str(share / 'config/demo_hud.yaml')),
        Node(package='project_support', executable='demo_hud', output='screen',
             parameters=[{'use_sim_time': True,
                          'project_root': LaunchConfiguration('project_root'),
                          'config_file': LaunchConfiguration('config_file')}]),
    ])
