import time

import carla
import rclpy
from rclpy.node import Node


class CarlaSpectatorFollower(Node):
    def __init__(self):
        super().__init__('carla_spectator_follower')

        self.declare_parameter('host', 'localhost')
        self.declare_parameter('port', 2000)
        self.declare_parameter('role_name', 'ego_vehicle')

        self.declare_parameter('distance', 8.0)
        self.declare_parameter('height', 3.5)
        self.declare_parameter('pitch', -15.0)

        self.host = self.get_parameter('host').value
        self.port = self.get_parameter('port').value
        self.role_name = self.get_parameter('role_name').value

        self.distance = self.get_parameter('distance').value
        self.height = self.get_parameter('height').value
        self.pitch = self.get_parameter('pitch').value

        self.client = None
        self.world = None
        self.ego = None

        self.last_log_time = 0.0

        self.timer = self.create_timer(0.05, self.update_camera)

        self.get_logger().info(
            'CARLA spectator follower started '
            f'(role={self.role_name})'
        )

    def connect(self):
        try:
            self.client = carla.Client(self.host, self.port)
            self.client.set_timeout(1.0)

            self.world = self.client.get_world()

            self.get_logger().info(
                f'Connected to CARLA at {self.host}:{self.port}'
            )

            return True

        except Exception:
            self.client = None
            self.world = None
            return False

    def find_ego(self):
        if self.world is None:
            return None

        try:
            vehicles = self.world.get_actors().filter('vehicle.*')

            for vehicle in vehicles:
                if (
                    vehicle.attributes.get('role_name', '')
                    == self.role_name
                ):
                    return vehicle

        except RuntimeError:
            self.world = None

        return None

    def update_camera(self):
        if self.world is None:
            if not self.connect():
                return

        if self.ego is None or not self.ego.is_alive:
            self.ego = self.find_ego()

            if self.ego is None:
                now = time.time()

                if now - self.last_log_time > 2.0:
                    self.get_logger().info(
                        f'Waiting for {self.role_name}...'
                    )
                    self.last_log_time = now

                return

            self.get_logger().info(
                f'Found ego vehicle: {self.ego.type_id}'
            )

        try:
            tf = self.ego.get_transform()
            forward = tf.get_forward_vector()

            camera_location = carla.Location(
                x=tf.location.x - forward.x * self.distance,
                y=tf.location.y - forward.y * self.distance,
                z=tf.location.z + self.height,
            )

            camera_rotation = carla.Rotation(
                pitch=self.pitch,
                yaw=tf.rotation.yaw,
                roll=0.0,
            )

            camera_transform = carla.Transform(
                camera_location,
                camera_rotation,
            )

            self.world.get_spectator().set_transform(
                camera_transform
            )

        except RuntimeError:
            self.ego = None
            self.world = None


def main(args=None):
    rclpy.init(args=args)

    node = CarlaSpectatorFollower()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass

    node.destroy_node()

    if rclpy.ok():
        rclpy.shutdown()


if __name__ == '__main__':
    main()
