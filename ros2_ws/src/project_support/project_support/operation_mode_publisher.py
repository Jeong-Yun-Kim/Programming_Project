import rclpy

from rclpy.node import Node
from rclpy.qos import (
    QoSProfile,
    ReliabilityPolicy,
    DurabilityPolicy,
)

from autoware_adapi_v1_msgs.msg import OperationModeState


class OperationModePublisher(Node):
    def __init__(self):
        super().__init__('project_operation_mode_publisher')

        qos = QoSProfile(
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )

        self.system_pub = self.create_publisher(
            OperationModeState,
            '/system/operation_mode/state',
            qos
        )

        self.api_pub = self.create_publisher(
            OperationModeState,
            '/api/operation_mode/state',
            qos
        )

        self.timer = self.create_timer(0.2, self.publish_state)

        self.get_logger().info(
            'Publishing AUTONOMOUS operation mode to '
            '/system/operation_mode/state and /api/operation_mode/state'
        )

    def publish_state(self):
        msg = OperationModeState()

        msg.stamp = self.get_clock().now().to_msg()

        msg.mode = OperationModeState.AUTONOMOUS
        msg.is_autoware_control_enabled = True
        msg.is_in_transition = False

        msg.is_stop_mode_available = True
        msg.is_autonomous_mode_available = True
        msg.is_local_mode_available = True
        msg.is_remote_mode_available = True

        self.system_pub.publish(msg)
        self.api_pub.publish(msg)


def main(args=None):
    rclpy.init(args=args)

    node = OperationModePublisher()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass

    node.destroy_node()

    if rclpy.ok():
        rclpy.shutdown()


if __name__ == '__main__':
    main()
