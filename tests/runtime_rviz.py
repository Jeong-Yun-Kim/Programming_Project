#!/usr/bin/env python3
"""Opt-in integration test; requires a running, idle start_experiment:=false stack."""
import json
import math
import os
from pathlib import Path
import signal
import subprocess
import sys
import time

import carla
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, DurabilityPolicy
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Odometry
from autoware_vehicle_msgs.msg import Engage
import yaml

ROOT = Path(__file__).resolve().parents[1]
OUTPUT = ROOT / 'results/runtime_checks'
DIRECTORY = OUTPUT / 'stock/rviz'


def main():
    OUTPUT.mkdir(parents=True, exist_ok=True)
    old = set(DIRECTORY.glob('run_*.json'))
    rclpy.init()
    node = Node('rviz_goal_integration_test')
    publisher = node.create_publisher(PoseStamped, '/planning/mission_planning/goal', 10)
    state = dict(engaged=False, speed=0.)
    node.create_subscription(Engage, '/api/autoware/get/engage',
                             lambda m: state.update(engaged=m.engage),
                             QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
    node.create_subscription(Odometry, '/localization/kinematic_state',
                             lambda m: state.update(speed=m.twist.twist.linear.x), 10)
    scenarios = yaml.safe_load((ROOT/'configs/scenarios.yaml').read_text())['scenarios']
    log = (OUTPUT/'rviz_runtime.log').open('w')
    process = subprocess.Popen(['ros2', 'launch', 'project_support', 'experiment.launch.py',
                                'goal_mode:=rviz', f'results_dir:={OUTPUT}'],
                               stdout=log, stderr=subprocess.STDOUT, start_new_session=True)
    def spin(seconds):
        deadline = time.monotonic()+seconds
        while time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=.1)
            assert process.poll() is None, 'RViz manager exited unexpectedly'
    def records():
        return [json.loads(p.read_text()) for p in sorted(set(DIRECTORY.glob('run_*.json'))-old)]
    def wait(predicate, timeout=60):
        deadline = time.monotonic()+timeout
        while not predicate():
            assert time.monotonic() < deadline, f'Timeout; records={records()}'
            spin(.1)
    def send(pose, frame='map'):
        msg = PoseStamped()
        msg.header.frame_id = frame
        msg.header.stamp = node.get_clock().now().to_msg()
        msg.pose.position.x, msg.pose.position.y, msg.pose.position.z = (float(pose[k]) for k in ('x','y','z'))
        msg.pose.orientation.z = math.sin(pose['yaw']/2)
        msg.pose.orientation.w = math.cos(pose['yaw']/2)
        publisher.publish(msg)
    try:
        spin(5)
        assert not records() and not state['engaged'], 'RViz mode sent an automatic goal/engage'
        print('PASS: no automatic RViz goal', flush=True)
        # Gate is disengaged and previous scenario cleanup is complete. Reset
        # only the ego transform/velocities; leave the interface as tick owner.
        client = carla.Client('localhost', 2000)
        client.set_timeout(2.)
        world = client.get_world()
        world.wait_for_tick(2.)
        vehicle = next(a for a in world.get_actors().filter('vehicle.*') if a.attributes.get('role_name')=='ego_vehicle')
        p = scenarios['straight_30m']['start_pose']
        vehicle.set_transform(carla.Transform(carla.Location(x=p['x'], y=-p['y'], z=p['z']),
                                              carla.Rotation(yaw=-math.degrees(p['yaw']))))
        vehicle.set_target_velocity(carla.Vector3D())
        vehicle.set_target_angular_velocity(carla.Vector3D())
        spin(3)
        send(scenarios['straight_30m']['goal_pose'], 'odom')
        spin(1)
        assert not records(), 'Invalid frame should be rejected before route creation'
        send(dict(x=10000.,y=10000.,z=0.,yaw=0.))
        wait(lambda: len(records()) == 1 and records()[0].get('cleanup_success') is True)
        assert records()[0]['status'] == 'failed' and 'invalid_goal' in records()[0]['reason']
        print('PASS: invalid lane/frame rejected; manager remains alive', flush=True)
        send(scenarios['curve_01']['goal_pose'])
        wait(lambda: len(records()) == 2 and records()[1]['status'] == 'running' and state['speed'] > .5)
        send(scenarios['straight_30m']['goal_pose'])
        wait(lambda: len(records()) == 3 and records()[2].get('cleanup_success') is True)
        assert records()[1]['reason'] == 'superseded_by_rviz_goal'
        assert records()[2]['status'] == 'success'
        print('PASS: moving goal replacement -> stop/clear/new route/auto engage/goal success', flush=True)
        assert not state['engaged']
    finally:
        if process.poll() is None:
            os.killpg(process.pid, signal.SIGINT)
            try:
                process.wait(timeout=15)
            except subprocess.TimeoutExpired:
                os.killpg(process.pid, signal.SIGTERM)
                process.wait(timeout=10)
        log.close()
        node.destroy_node()
        rclpy.shutdown()
    print(f'Runtime RViz checks passed; records: {DIRECTORY}', flush=True)


if __name__ == '__main__':
    main()
