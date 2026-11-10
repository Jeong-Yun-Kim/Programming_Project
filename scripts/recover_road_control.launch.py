"""Restore only the three existing control components after a container failure.

No vehicle interface, ego, gate, planning or simulation ownership is restarted.
Stock/selector parameter snapshots are required; shift configuration/remaps are
read from the installed CARLA launch. This is a recovery tool, not active control.
"""
from pathlib import Path
import xml.etree.ElementTree as ET

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import ComposableNodeContainer, Node
from launch_ros.descriptions import ComposableNode
import yaml


def setup(context):
    folder = Path(LaunchConfiguration('snapshot_directory').perform(context))
    descriptions = []
    for name, package in [('trajectory_follower', 'autoware_trajectory_follower_node'),
                          ('external_cmd_selector', 'autoware_external_cmd_selector')]:
        data = yaml.safe_load((folder / (name + '_original.yaml')).read_text())
        if name == 'trajectory_follower':
            data['remaps']['~/output/control_cmd'] = '/project/nmpc/stock/control_cmd'
        else:
            data['remaps']['~/output/heartbeat'] = '/project/nmpc/stock/heartbeat'
        descriptions.append(ComposableNode(package=package, plugin=data['plugin'], name=name,
            parameters=[data['parameters']], remappings=list(data['remaps'].items())))
    share = Path(get_package_share_directory('autoware_carla_interface'))
    component = next(c for c in ET.parse(share / 'launch/autoware_carla_interface.launch.xml').iter('composable_node')
                     if c.get('name') == 'autoware_shift_decider')
    shift_config = Path(get_package_share_directory('autoware_launch')) / 'config/control/shift_decider/shift_decider.param.yaml'
    descriptions.append(ComposableNode(package=component.get('pkg'), plugin=component.get('plugin'),
        name=component.get('name'), parameters=[str(shift_config)],
        remappings=[(r.get('from'), r.get('to')) for r in component.findall('remap')]))
    return [ComposableNodeContainer(name='e2e_control_container', namespace='',
        package='rclcpp_components', executable='component_container_mt', output='screen',
        composable_node_descriptions=descriptions),
        Node(package='project_support', executable='nmpc_road_gate', output='screen')]


def generate_launch_description():
    return LaunchDescription([DeclareLaunchArgument('snapshot_directory'), OpaqueFunction(function=setup)])
