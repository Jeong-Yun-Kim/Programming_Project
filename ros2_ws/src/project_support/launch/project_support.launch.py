from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    use_sim_time = LaunchConfiguration('use_sim_time')

    return LaunchDescription([
        DeclareLaunchArgument(
            'use_sim_time',
            default_value='true',
            description='Use CARLA simulation clock'
        ),

        Node(
            package='project_support',
            executable='operation_mode_publisher',
            name='project_operation_mode_publisher',
            output='screen',
            parameters=[
                {'use_sim_time': use_sim_time}
            ],
        ),

        Node(
            package='project_support',
            executable='dummy_planning_inputs',
            name='dummy_planning_inputs',
            output='screen',
            parameters=[
                {'use_sim_time': use_sim_time}
            ],
        ),
    ])
