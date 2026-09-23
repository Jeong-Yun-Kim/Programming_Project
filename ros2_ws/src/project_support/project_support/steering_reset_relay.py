"""Pass gate commands through, with a leased neutral command during run preparation."""
import time

import rclpy
from rclpy.clock import Clock, ClockType
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from autoware_control_msgs.msg import Control
from autoware_vehicle_msgs.msg import Engage
from nav_msgs.msg import Odometry
from std_msgs.msg import Bool


class SteeringResetRelay(Node):
    def __init__(self):
        super().__init__('steering_reset_relay')
        self.reset_wall = self.odom_wall = float('-inf')
        self.engaged = True
        self.speed = float('inf')
        self.pub = self.create_publisher(Control, '/experiment/control_cmd', 1)
        self.create_subscription(Control, '/control/command/control_cmd', self.on_control, 1)
        self.create_subscription(Bool, '/experiment/steering_reset', self.on_reset, 1)
        self.create_subscription(Odometry, '/localization/kinematic_state', self.on_odometry, 1)
        qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(Engage, '/api/autoware/get/engage', self.on_engage, qos)
        self.create_timer(0.05, self.publish_neutral, clock=Clock(clock_type=ClockType.STEADY_TIME))

    def on_reset(self, msg):
        self.reset_wall = time.monotonic() if msg.data else float('-inf')

    def on_odometry(self, msg):
        self.speed = abs(msg.twist.twist.linear.x)
        self.odom_wall = time.monotonic()

    def on_engage(self, msg):
        self.engaged = msg.engage

    def resetting(self):
        now = time.monotonic()
        return (now-self.reset_wall < 0.5 and now-self.odom_wall < 0.5
                and not self.engaged and self.speed < 0.05)

    def on_control(self, msg):
        if self.resetting():
            self.publish_neutral()
        else:
            self.pub.publish(msg)

    def publish_neutral(self):
        if not self.resetting():
            return
        msg = Control()
        msg.stamp = msg.lateral.stamp = msg.longitudinal.stamp = self.get_clock().now().to_msg()
        msg.lateral.steering_tire_angle = 0.0
        msg.longitudinal.velocity = 0.0
        msg.longitudinal.acceleration = -1.5
        self.pub.publish(msg)


def main(args=None):
    rclpy.init(args=args)
    node = SteeringResetRelay()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
