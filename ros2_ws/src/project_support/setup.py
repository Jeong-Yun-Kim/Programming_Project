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
            ['../../../configs/scenarios.yaml'],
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
            'steering_reset_relay = project_support.steering_reset_relay:main',
            'dummy_planning_inputs = project_support.dummy_planning_inputs:main',
            'operation_mode_publisher = project_support.operation_mode_publisher:main',
            'baseline_manager = project_support.baseline_manager:main',
            'baseline_logger = project_support.baseline_logger:main',
            'carla_spectator_follower = project_support.carla_spectator_follower:main',
        ],
    },
)
