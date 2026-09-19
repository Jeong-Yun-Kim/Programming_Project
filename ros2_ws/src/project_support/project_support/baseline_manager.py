import math

import rclpy
from rclpy.node import Node

from autoware_adapi_v1_msgs.srv import SetRoutePoints
from autoware_planning_msgs.msg import Trajectory
from autoware_vehicle_msgs.msg import Engage
from nav_msgs.msg import Odometry
from tier4_control_msgs.msg import GateMode


class BaselineManager(Node):
    def __init__(self):
        super().__init__('baseline_manager')

        # Fixed Town05 baseline route
        # Spawn:
        #   CARLA  (-164.732, -95.142, yaw=-179.914 deg)
        # Goal:
        #   ROS map (-194.731781, +95.187126)
        self.declare_parameter('goal_x', -194.731781)
        self.declare_parameter('goal_y', 95.187126)
        self.declare_parameter('goal_yaw', 3.1400863694)
        self.declare_parameter('auto_engage', True)

        self.goal_x = float(self.get_parameter('goal_x').value)
        self.goal_y = float(self.get_parameter('goal_y').value)
        self.goal_yaw = float(self.get_parameter('goal_yaw').value)
        self.auto_engage = bool(
            self.get_parameter('auto_engage').value
        )

        self.localized = False
        self.route_set = False
        self.trajectory_ready = False

        self.route_future = None
        self.next_route_retry_ns = 0

        self.engage_publish_count = 0
        self.engage_finished = False

        # --------------------------------------------------
        # Inputs
        # --------------------------------------------------
        self.create_subscription(
            Odometry,
            '/localization/kinematic_state',
            self.on_odometry,
            10,
        )

        self.create_subscription(
            Trajectory,
            '/planning/trajectory',
            self.on_trajectory,
            10,
        )

        # --------------------------------------------------
        # Route API
        # --------------------------------------------------
        self.route_client = self.create_client(
            SetRoutePoints,
            '/api/routing/set_route_points',
        )

        # --------------------------------------------------
        # Vehicle command gate
        # --------------------------------------------------
        self.gate_mode_pub = self.create_publisher(
            GateMode,
            '/control/gate_mode_cmd',
            10,
        )

        self.engage_pub = self.create_publisher(
            Engage,
            '/autoware/engage',
            10,
        )

        self.timer = self.create_timer(
            0.1,
            self.update,
        )

        self.get_logger().info(
            'Baseline manager started'
        )

        self.get_logger().info(
            f'Route goal: '
            f'x={self.goal_x:.3f}, '
            f'y={self.goal_y:.3f}, '
            f'yaw={math.degrees(self.goal_yaw):.3f} deg'
        )

    def on_odometry(self, msg):
        if not self.localized:
            self.localized = True

            self.get_logger().info(
                'Localization ready'
            )

    def on_trajectory(self, msg):
        if (
            self.route_set
            and not self.trajectory_ready
            and len(msg.points) > 0
        ):
            self.trajectory_ready = True

            self.get_logger().info(
                f'Planning trajectory ready '
                f'({len(msg.points)} points)'
            )

    def send_route_request(self):
        request = SetRoutePoints.Request()

        request.header.stamp = self.get_clock().now().to_msg()
        request.header.frame_id = 'map'

        request.option.allow_goal_modification = True

        request.goal.position.x = self.goal_x
        request.goal.position.y = self.goal_y
        request.goal.position.z = 0.0

        request.goal.orientation.x = 0.0
        request.goal.orientation.y = 0.0
        request.goal.orientation.z = math.sin(
            self.goal_yaw / 2.0
        )
        request.goal.orientation.w = math.cos(
            self.goal_yaw / 2.0
        )

        request.waypoints = []

        self.get_logger().info(
            'Requesting baseline route...'
        )

        self.route_future = self.route_client.call_async(
            request
        )

    def process_route_response(self):
        if self.route_future is None:
            return

        if not self.route_future.done():
            return

        try:
            response = self.route_future.result()

            if response.status.success:
                self.route_set = True

                self.get_logger().info(
                    'Baseline route set successfully'
                )

            else:
                self.get_logger().warning(
                    'Route request failed: '
                    f'code={response.status.code}, '
                    f'message="{response.status.message}". '
                    'Retrying...'
                )

                self.next_route_retry_ns = (
                    self.get_clock().now().nanoseconds
                    + int(2.0e9)
                )

        except Exception as exc:
            self.get_logger().warning(
                f'Route service error: {exc}. Retrying...'
            )

            self.next_route_retry_ns = (
                self.get_clock().now().nanoseconds
                + int(2.0e9)
            )

        self.route_future = None

    def publish_engage(self):
        gate = GateMode()
        gate.data = GateMode.AUTO
        self.gate_mode_pub.publish(gate)

        engage = Engage()
        engage.stamp = self.get_clock().now().to_msg()
        engage.engage = True
        self.engage_pub.publish(engage)

        self.engage_publish_count += 1

        if self.engage_publish_count >= 10:
            self.engage_finished = True

            self.get_logger().info(
                'AUTO gate + engage=true sent. '
                'Baseline vehicle is armed.'
            )

    def update(self):
        # Wait for CARLA ground-truth localization.
        if not self.localized:
            return

        # Handle asynchronous route response.
        if self.route_future is not None:
            self.process_route_response()
            return

        # Route not established yet.
        if not self.route_set:
            now_ns = self.get_clock().now().nanoseconds

            if now_ns < self.next_route_retry_ns:
                return

            if not self.route_client.service_is_ready():
                return

            self.send_route_request()
            return

        # Route exists; wait for actual planning result.
        if not self.trajectory_ready:
            return

        if not self.auto_engage:
            return

        # Publish multiple times so startup timing does not
        # cause the one-shot command to be missed.
        if not self.engage_finished:
            self.publish_engage()


def main(args=None):
    rclpy.init(args=args)

    node = BaselineManager()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass

    node.destroy_node()

    if rclpy.ok():
        rclpy.shutdown()


if __name__ == '__main__':
    main()
