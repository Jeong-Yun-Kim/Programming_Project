"""Passive handoff evidence: subscriptions and graph inspection only."""

import argparse
import json
from pathlib import Path
import time

from autoware_control_msgs.msg import Control
from nav_msgs.msg import Odometry
import rclpy
from rclpy.clock import Clock, ClockType
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import DurabilityPolicy, QoSProfile
from rosidl_runtime_py.convert import message_to_ordereddict
from std_msgs.msg import Float64MultiArray, String


class Observer(Node):
    """Record exact command receipts and every measured odometry sample."""

    def __init__(self, folder):
        super().__init__('strict_handoff_passive_audit', enable_rosout=False,
                         parameter_overrides=[Parameter('use_sim_time', value=True)])
        self.phase = None
        self.router = None
        self.state = None
        self.counts = {'road': 0, 'parking': 0, 'parking_movement': 0}
        self.stream = (folder / 'handoff_events.jsonl').open('x')
        self.graph = (folder / 'ownership_observer.jsonl').open('x')
        event = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(String, '/parking/status', self.on_phase, event)
        self.create_subscription(String, '/project/nmpc/road_owner/status', self.on_router,
                                 event)
        self.create_subscription(Odometry, '/localization/kinematic_state', self.on_state, 100)
        self.create_subscription(Control, '/project/nmpc/active/control_cmd', self.on_road, 100)
        self.create_subscription(Float64MultiArray, '/carla/parking/control', self.on_parking, 100)
        self.create_timer(.05, self.record, clock=Clock(clock_type=ClockType.STEADY_TIME))

    def write(self, kind, **details):
        row = {'kind': kind, 'epoch': time.time(), 'wall': time.monotonic(),
               'sim': self.get_clock().now().nanoseconds * 1e-9,
               'state': self.state, 'phase': self.phase, **details}
        self.stream.write(json.dumps(row, allow_nan=False) + '\n')
        self.stream.flush()

    def on_state(self, message):
        self.state = {'stamp': message.header.stamp.sec + message.header.stamp.nanosec * 1e-9,
                      'speed_mps': message.twist.twist.linear.x, 'epoch': time.time()}
        self.write('odometry')

    def on_phase(self, message):
        self.phase = message.data
        self.write('phase')

    def on_router(self, message):
        new = json.loads(message.data)
        previous = self.router.get('last_rejection') if self.router else None
        if new.get('last_rejection') and new['last_rejection'] != previous:
            self.write('rejection', diagnostic=new['last_rejection'])
        self.router = new

    def on_road(self, message):
        self.counts['road'] += 1
        self.write('road_command', command=message_to_ordereddict(message))

    def on_parking(self, message):
        self.counts['parking'] += 1
        self.counts['parking_movement'] += int(message.data[0] > 0)
        self.write('parking_command', command=list(message.data))

    def record(self):
        topics = {'road': '/project/nmpc/active/control_cmd',
                  'parking_shared_endpoint': '/carla/parking/control',
                  'auto_input': '/trajectory_follower/control_cmd',
                  'stock_observer': '/project/nmpc/stock/control_cmd'}
        row = {'wall': time.monotonic(), 'epoch': time.time(),
               'sim': self.get_clock().now().nanoseconds * 1e-9,
               'phase': self.phase, 'router': self.router, 'messages': self.counts.copy(),
               'publishers': {name: [p.node_name for p in
                                     self.get_publishers_info_by_topic(topic)]
                              for name, topic in topics.items()}}
        self.graph.write(json.dumps(row, allow_nan=False) + '\n')
        self.graph.flush()


def main():
    """Stop on a project-owned sentinel; never publish or advance CARLA."""
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('folder', type=Path)
    folder = parser.parse_args().folder
    rclpy.init(args=[])
    node = Observer(folder)
    try:
        while rclpy.ok() and not (folder / 'stop_observer').exists():
            rclpy.spin_once(node, timeout_sec=.2)
    finally:
        node.stream.close()
        node.graph.close()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
