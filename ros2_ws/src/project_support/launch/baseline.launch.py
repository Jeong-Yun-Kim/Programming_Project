import os

from ament_index_python.packages import get_package_share_directory

from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    IncludeLaunchDescription,
    OpaqueFunction,
)
from launch.launch_description_sources import AnyLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch.conditions import IfCondition
from project_support.scenarios import load_scenario, carla_spawn_string
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def launch_setup(context):
    if LaunchConfiguration('controller').perform(context) != 'stock':
        raise ValueError('baseline.launch.py runs stock MPC/PID; use experiment.launch.py to attach another controller')
    use_sim_time = LaunchConfiguration('use_sim_time')

    map_path = LaunchConfiguration('map_path')

    carla_interface_launch = os.path.join(
        get_package_share_directory('autoware_carla_interface'),
        'launch',
        'autoware_carla_interface.launch.xml'
    )
    if LaunchConfiguration('nmpc_control_container').perform(context).lower() == 'true':
        from project_support.nmpc.launch_config import nmpc_ready_control_launch
        carla_interface_launch = nmpc_ready_control_launch(carla_interface_launch)

    autoware_launch = os.path.join(
        get_package_share_directory('autoware_launch'),
        'launch',
        'autoware.launch.xml'
    )

    scenario = load_scenario(LaunchConfiguration("scenarios_file").perform(context),
                             LaunchConfiguration("scenario").perform(context))
    sensor_mapping = LaunchConfiguration('sensor_mapping_file').perform(context)
    return [
        Node(package='project_support', executable='nmpc_road_gate', output='screen',
             condition=IfCondition(LaunchConfiguration('nmpc_control_container'))),
        # --------------------------------------------------
        # CARLA spectator chase camera
        # --------------------------------------------------
        Node(
            package='project_support',
            executable='carla_spectator_follower',
            name='carla_spectator_follower',
            output='screen',
            parameters=[
                {'host': LaunchConfiguration('carla_host')},
                {'port': LaunchConfiguration('carla_port')},
                {'role_name': 'ego_vehicle'},
                {'distance': 8.0},
                {'height': 3.5},
                {'pitch': -15.0},
            ],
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
                'spawn_point': carla_spawn_string(scenario),
                'host': LaunchConfiguration('carla_host'),
                'port': LaunchConfiguration('carla_port'),
                'use_light_weight_sensor_mapping': 'True',
                'use_e2e_planning': 'True',
                'max_real_delta_seconds': LaunchConfiguration('carla_wall_step_s'),
                **({'sensor_mapping_file': sensor_mapping} if sensor_mapping else {}),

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
                'rviz': LaunchConfiguration('rviz'),
                'launch_rviz_adaptors': 'false',
            }.items(),
        ),

        # A single manager owns both scenario and RViz route requests.
        # Disable stock RViz adaptors above to avoid duplicate clear/set calls.
        IncludeLaunchDescription(
            AnyLaunchDescriptionSource(os.path.join(
                get_package_share_directory('project_support'), 'launch', 'experiment.launch.py')),
            condition=IfCondition(LaunchConfiguration('start_experiment')),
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
                {'publish_objects': ParameterValue(LaunchConfiguration('publish_dummy_objects'), value_type=bool)},
            ],
        ),
    ]


def generate_launch_description():
    share = get_package_share_directory('project_support')
    defaults = dict(
        map_path=os.path.expanduser('~/autoware_data/maps/Town05'),
        sensor_mapping_file='',
        publish_dummy_objects='true',
        carla_wall_step_s='0.05',
        nmpc_control_container='false',
        use_sim_time='true', goal_mode='scenario', scenario='straight_30m', controller='stock',
        scenarios_file=os.path.join(share, 'config', 'scenarios.yaml'),
        results_dir=os.path.expanduser('~/Programming_Project/results'),
        goal_topic='/planning/mission_planning/goal', runs='1',
        carla_host='localhost', carla_port='2000', settle_s='3.0',
        preparation_timeout_s='90.0', run_timeout_s='120.0', shutdown_on_complete='false',
        steering_reset_tolerance_rad='0.03', steering_reset_timeout_s='5.0',
        # -1 leaves completion tolerances to the manager's scenario defaults.
        goal_position_tolerance_m='-1.0', goal_yaw_tolerance_deg='-1.0',
        goal_speed_tolerance_mps='-1.0', goal_hold_s='1.0',
        start_experiment='true', rviz='true')
    return LaunchDescription(
        [DeclareLaunchArgument(k, default_value=v) for k, v in defaults.items()]
        + [OpaqueFunction(function=launch_setup)])
