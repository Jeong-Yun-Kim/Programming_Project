from glob import glob
import os

from setuptools import find_packages, setup


package_name = 'project_support'


setup(
    name=package_name,
    version='0.1.0',

    packages=find_packages(exclude=['test']),

    data_files=[
        (
            'share/ament_index/resource_index/packages',
            ['resource/' + package_name],
        ),
        (
            'share/' + package_name,
            ['package.xml'],
        ),
        (
            os.path.join('share', package_name, 'launch'),
            glob('launch/*.launch.py'),
        ),
        (
            os.path.join('share', package_name, 'config'),
            ['../../../configs/scenarios.yaml', '../../../configs/demo_hud.yaml'],
        ),
    ],

    install_requires=['setuptools'],
    zip_safe=True,

    maintainer='kjy',
    maintainer_email='jeongyun061030@gmail.com',

    description='Support nodes for the CARLA-Autoware programming project.',
    license='Apache-2.0',

    entry_points={
        'console_scripts': [
            'nmpc_road_gate = project_support.nmpc_road_gate:main',
            'nmpc_shadow_node = project_support.nmpc_shadow_node:main',
            'demo_hud = project_support.demo_hud:main',
            'carla_ground_truth_objects = project_support.carla_ground_truth_objects:main',
            'carla_traffic_light_bridge = project_support.carla_traffic_light_bridge:main',
            'carla_traffic_light_test_controller = project_support.carla_traffic_light_test_controller:main',
            'dummy_planning_inputs = project_support.dummy_planning_inputs:main',
            'operation_mode_publisher = project_support.operation_mode_publisher:main',
            'baseline_manager = project_support.baseline_manager:main',
            'baseline_logger = project_support.baseline_logger:main',
            'carla_spectator_follower = project_support.carla_spectator_follower:main',
        ],
    },
)
