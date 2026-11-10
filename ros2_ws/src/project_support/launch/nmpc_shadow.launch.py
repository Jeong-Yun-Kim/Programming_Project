"""Opt-in observer with its isolated solver dependency and bounded BLAS threads."""

from pathlib import Path

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution


def generate_launch_description():
    root = LaunchConfiguration('project_root')
    return LaunchDescription(
        [
            DeclareLaunchArgument(
                'project_root', default_value=str(Path.home() / 'Programming_Project')
            ),
            ExecuteProcess(
                cmd=[
                    PathJoinSubstitution([root, '.venv/nmpc/bin/python']),
                    '-m',
                    'project_support.nmpc_shadow_node',
                    '--ros-args',
                    '-p',
                    ['project_root:=', root],
                ],
                additional_env={
                    'OPENBLAS_NUM_THREADS': '1',
                    'OMP_NUM_THREADS': '1',
                    'MKL_NUM_THREADS': '1',
                },
                output='screen',
            ),
        ]
    )
