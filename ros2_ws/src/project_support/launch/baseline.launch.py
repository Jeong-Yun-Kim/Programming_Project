import os

from ament_index_python.packages import get_package_share_directory

from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    IncludeLaunchDescription,
)
from launch.launch_description_sources import AnyLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    use_sim_time = LaunchConfiguration('use_sim_time')

    home = os.path.expanduser('~')
    map_path = os.path.join(
        home,
        'autoware_data',
        'maps',
        'Town05'
    )

    carla_interface_launch = os.path.join(
        get_package_share_directory('autoware_carla_interface'),
        'launch',
        'autoware_carla_interface.launch.xml'
    )

    autoware_launch = os.path.join(
        get_package_share_directory('autoware_launch'),
        'launch',
        'autoware.launch.xml'
    )

    return LaunchDescription([

        # --------------------------------------------------
        # CARLA spectator chase camera
        # --------------------------------------------------
        Node(
            package='project_support',
            executable='carla_spectator_follower',
            name='carla_spectator_follower',
            output='screen',
            parameters=[
                {'host': 'localhost'},
                {'port': 2000},
                {'role_name': 'ego_vehicle'},
                {'distance': 8.0},
                {'height': 3.5},
                {'pitch': -15.0},
            ],
        ),
        DeclareLaunchArgument(
            'use_sim_time',
            default_value='true',
        ),

        # --------------------------------------------------
        # CARLA <-> Autoware interface
        # Includes:
        # - CARLA state publisher
        # - vehicle interface
        # - stock MPC + PID trajectory follower
        # - vehicle command gate
        # --------------------------------------------------
        IncludeLaunchDescription(
            AnyLaunchDescriptionSource(
                carla_interface_launch
            ),
            launch_arguments={
                'map_path': map_path,
                'vehicle_type': 'vehicle.lincoln.mkz_2020',
                'spawn_point':
                    '-164.732,-95.142,0.3,0.0,0.0,-179.914',
                'use_light_weight_sensor_mapping': 'True',
                'use_e2e_planning': 'True',

            }.items(),
        ),

        # --------------------------------------------------
        # Autoware map + planning + API + RViz
        # Localization/control/perception are intentionally
        # not launched here.
        # --------------------------------------------------
        IncludeLaunchDescription(
            AnyLaunchDescriptionSource(
                autoware_launch
            ),
            launch_arguments={
                'map_path': map_path,
                'vehicle_model': 'sample_vehicle',
                'sensor_model': 'carla_sensor_kit',
                'use_sim_time': use_sim_time,

                'launch_vehicle': 'false',
                'launch_system': 'false',
                'launch_sensing': 'false',
                'launch_localization': 'false',
                'launch_perception': 'false',
                'launch_planning': 'true',
                'launch_control': 'false',
                'launch_api': 'true',

                'is_simulation': 'true',
                'rviz': 'true',
            }.items(),
        ),

        # --------------------------------------------------
        # Baseline data logger
        # --------------------------------------------------
        Node(
            package='project_support',
            executable='baseline_logger',
            name='baseline_logger',
            output='screen',
            parameters=[
                {'use_sim_time': use_sim_time},
                {'controller_name': 'autoware_stock'},
                {
                    'output_dir':
                    '~/Programming_Project/logs/baseline'
                },
                {'goal_x': -194.731781},
                {'goal_y': 95.187126},
                {'goal_yaw': 3.1400863694},
            ],
        ),

        # --------------------------------------------------
        # Baseline route + automatic engage
        # --------------------------------------------------
        Node(
            package='project_support',
            executable='baseline_manager',
            name='baseline_manager',
            output='screen',
            parameters=[
                {'use_sim_time': use_sim_time},
                {'goal_x': -194.731781},
                {'goal_y': 95.187126},
                {'goal_yaw': 3.1400863694},
                {'auto_engage': True},
            ],
        ),

        # --------------------------------------------------
        # Project support
        # --------------------------------------------------
        Node(
            package='project_support',
            executable='operation_mode_publisher',
            name='project_operation_mode_publisher',
            output='screen',
            parameters=[
                {'use_sim_time': use_sim_time},
            ],
        ),

        Node(
            package='project_support',
            executable='dummy_planning_inputs',
            name='dummy_planning_inputs',
            output='screen',
            parameters=[
                {'use_sim_time': use_sim_time},
            ],
        ),
    ])
