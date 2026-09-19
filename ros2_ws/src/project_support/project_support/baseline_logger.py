import csv
import math
import os
from datetime import datetime
from pathlib import Path

import rclpy
from rclpy.node import Node

from autoware_control_msgs.msg import Control
from autoware_planning_msgs.msg import Trajectory
from autoware_vehicle_msgs.msg import SteeringReport
from geometry_msgs.msg import AccelWithCovarianceStamped
from nav_msgs.msg import Odometry


def quaternion_to_yaw(q):
    siny_cosp = 2.0 * (q.w * q.z + q.x * q.y)
    cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
    return math.atan2(siny_cosp, cosy_cosp)


def wrap_angle(angle):
    return math.atan2(math.sin(angle), math.cos(angle))


class BaselineLogger(Node):
    def __init__(self):
        super().__init__('baseline_logger')

        self.declare_parameter(
            'output_dir',
            '~/Programming_Project/logs/baseline'
        )
        self.declare_parameter(
            'controller_name',
            'autoware_stock'
        )

        # Current fixed Town05 baseline goal
        self.declare_parameter('goal_x', -194.731781)
        self.declare_parameter('goal_y', 95.187126)
        self.declare_parameter('goal_yaw', 3.1400863694)

        self.output_dir = os.path.expanduser(
            self.get_parameter('output_dir').value
        )
        self.controller_name = str(
            self.get_parameter('controller_name').value
        )

        self.goal_x = float(self.get_parameter('goal_x').value)
        self.goal_y = float(self.get_parameter('goal_y').value)
        self.goal_yaw = float(self.get_parameter('goal_yaw').value)

        self.trajectory = None
        self.acceleration = None
        self.steering = None
        self.control = None

        self.first_ros_time = None
        self.row_count = 0

        self.create_subscription(
            Trajectory,
            '/planning/trajectory',
            self.on_trajectory,
            10,
        )

        self.create_subscription(
            AccelWithCovarianceStamped,
            '/localization/acceleration',
            self.on_acceleration,
            10,
        )

        self.create_subscription(
            SteeringReport,
            '/vehicle/status/steering_status',
            self.on_steering,
            10,
        )

        self.create_subscription(
            Control,
            '/control/command/control_cmd',
            self.on_control,
            10,
        )

        # Odometry drives CSV sampling.
        self.create_subscription(
            Odometry,
            '/localization/kinematic_state',
            self.on_odometry,
            20,
        )

        Path(self.output_dir).mkdir(
            parents=True,
            exist_ok=True,
        )

        timestamp = datetime.now().strftime(
            '%Y%m%d_%H%M%S'
        )

        filename = (
            f'{self.controller_name}_{timestamp}.csv'
        )

        self.file_path = os.path.join(
            self.output_dir,
            filename,
        )

        self.csv_file = open(
            self.file_path,
            'w',
            newline='',
        )

        self.writer = csv.writer(self.csv_file)

        self.writer.writerow([
            'controller',
            'wall_time_iso',
            'ros_time_s',
            'elapsed_s',

            # Actual vehicle state
            'x_m',
            'y_m',
            'yaw_rad',
            'longitudinal_velocity_mps',
            'lateral_velocity_mps',
            'heading_rate_rps',

            # Measured vehicle signals
            'acceleration_x_mps2',
            'steering_tire_angle_rad',

            # Nearest reference point
            'reference_index',
            'reference_x_m',
            'reference_y_m',
            'reference_yaw_rad',
            'reference_velocity_mps',
            'reference_acceleration_mps2',
            'reference_front_wheel_angle_rad',

            # Tracking errors
            'cross_track_error_m',
            'yaw_error_rad',
            'velocity_error_mps',

            # Final gated control command
            'command_velocity_mps',
            'command_acceleration_mps2',
            'command_jerk_mps3',
            'command_steering_tire_angle_rad',
            'command_steering_rate_radps',

            # Goal metrics
            'goal_distance_m',
            'goal_yaw_error_rad',

            # Debug
            'trajectory_point_count',
        ])

        self.csv_file.flush()

        self.get_logger().info(
            f'Baseline logger started: {self.file_path}'
        )

    def on_trajectory(self, msg):
        if len(msg.points) > 0:
            self.trajectory = msg

    def on_acceleration(self, msg):
        self.acceleration = msg

    def on_steering(self, msg):
        self.steering = msg

    def on_control(self, msg):
        self.control = msg

    def find_nearest_reference(self, x, y):
        if self.trajectory is None:
            return None, None

        if not self.trajectory.points:
            return None, None

        nearest_index = 0
        nearest_distance_sq = float('inf')

        for i, point in enumerate(
            self.trajectory.points
        ):
            dx = x - point.pose.position.x
            dy = y - point.pose.position.y

            d2 = dx * dx + dy * dy

            if d2 < nearest_distance_sq:
                nearest_distance_sq = d2
                nearest_index = i

        return (
            nearest_index,
            self.trajectory.points[nearest_index]
        )

    def on_odometry(self, msg):
        # Do not write meaningless rows before planning exists.
        if self.trajectory is None:
            return

        stamp = msg.header.stamp

        ros_time = (
            float(stamp.sec)
            + float(stamp.nanosec) * 1e-9
        )

        if self.first_ros_time is None:
            self.first_ros_time = ros_time

        elapsed = ros_time - self.first_ros_time

        pose = msg.pose.pose
        twist = msg.twist.twist

        x = pose.position.x
        y = pose.position.y
        yaw = quaternion_to_yaw(
            pose.orientation
        )

        nearest_index, ref = (
            self.find_nearest_reference(x, y)
        )

        if ref is None:
            return

        ref_x = ref.pose.position.x
        ref_y = ref.pose.position.y
        ref_yaw = quaternion_to_yaw(
            ref.pose.orientation
        )

        # Position error expressed in the reference frame.
        dx = x - ref_x
        dy = y - ref_y

        cross_track_error = (
            -math.sin(ref_yaw) * dx
            + math.cos(ref_yaw) * dy
        )

        yaw_error = wrap_angle(
            yaw - ref_yaw
        )

        velocity_error = (
            twist.linear.x
            - ref.longitudinal_velocity_mps
        )

        # Measured acceleration
        acceleration_x = float('nan')

        if self.acceleration is not None:
            acceleration_x = (
                self.acceleration
                .accel
                .accel
                .linear
                .x
            )

        # Measured steering
        steering_angle = float('nan')

        if self.steering is not None:
            steering_angle = (
                self.steering.steering_tire_angle
            )

        # Final command
        cmd_velocity = float('nan')
        cmd_acceleration = float('nan')
        cmd_jerk = float('nan')
        cmd_steering = float('nan')
        cmd_steering_rate = float('nan')

        if self.control is not None:
            cmd_velocity = (
                self.control.longitudinal.velocity
            )
            cmd_acceleration = (
                self.control.longitudinal.acceleration
            )
            cmd_jerk = (
                self.control.longitudinal.jerk
            )

            cmd_steering = (
                self.control
                .lateral
                .steering_tire_angle
            )

            cmd_steering_rate = (
                self.control
                .lateral
                .steering_tire_rotation_rate
            )

        goal_dx = x - self.goal_x
        goal_dy = y - self.goal_y

        goal_distance = math.hypot(
            goal_dx,
            goal_dy,
        )

        goal_yaw_error = wrap_angle(
            yaw - self.goal_yaw
        )

        self.writer.writerow([
            self.controller_name,
            datetime.now().isoformat(
                timespec='milliseconds'
            ),
            ros_time,
            elapsed,

            x,
            y,
            yaw,
            twist.linear.x,
            twist.linear.y,
            twist.angular.z,

            acceleration_x,
            steering_angle,

            nearest_index,
            ref_x,
            ref_y,
            ref_yaw,
            ref.longitudinal_velocity_mps,
            ref.acceleration_mps2,
            ref.front_wheel_angle_rad,

            cross_track_error,
            yaw_error,
            velocity_error,

            cmd_velocity,
            cmd_acceleration,
            cmd_jerk,
            cmd_steering,
            cmd_steering_rate,

            goal_distance,
            goal_yaw_error,

            len(self.trajectory.points),
        ])

        self.row_count += 1

        # Periodic flush protects the log if CARLA/ROS crashes.
        if self.row_count % 20 == 0:
            self.csv_file.flush()

    def close_log(self):
        if not self.csv_file.closed:
            self.csv_file.flush()
            self.csv_file.close()

            self.get_logger().info(
                f'Saved {self.row_count} rows to '
                f'{self.file_path}'
            )


def main(args=None):
    rclpy.init(args=args)

    node = BaselineLogger()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.close_log()
        node.destroy_node()

        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
