import threading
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
        self.spectator = None
        self.tick_callback_id = None
        self.last_frame = None
        self.connection_failed = False
        self.camera_lock = threading.Lock()

        self.last_log_time = 0.0

        # This timer only discovers/reconnects actors. A separate 20 Hz camera
        # timer drifts against CARLA's 20 Hz ticks, repeating then skipping poses.
        self.timer = self.create_timer(0.5, self.update_connection)

        self.get_logger().info(
            'CARLA spectator follower started '
            f'(role={self.role_name})'
        )

    def connect(self):
        try:
            self.client = carla.Client(self.host, self.port)
            self.client.set_timeout(1.0)

            self.world = self.client.get_world()
            self.spectator = self.world.get_spectator()
            world = self.world
            self.tick_callback_id = world.on_tick(
                lambda snapshot: self.update_camera(snapshot, world))

            self.get_logger().info(
                f'Connected to CARLA at {self.host}:{self.port}'
            )

            return True

        except Exception:
            self.disconnect()
            return False

    def disconnect(self):
        with self.camera_lock:
            world, callback_id = self.world, self.tick_callback_id
            self.world = self.ego = self.spectator = self.client = None
            self.tick_callback_id = self.last_frame = None
            self.connection_failed = False
        if world is not None and callback_id is not None:
            try:
                world.remove_on_tick(callback_id)
            except RuntimeError:
                pass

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
            self.connection_failed = True

        return None

    def update_connection(self):
        if self.connection_failed:
            self.disconnect()
        if self.world is None:
            if not self.connect():
                return

        ego = self.ego
        if ego is None or not ego.is_alive:
            ego = self.find_ego()
            self.ego = ego

            if ego is None:
                now = time.monotonic()

                if now - self.last_log_time > 2.0:
                    self.get_logger().info(
                        f'Waiting for {self.role_name}...'
                    )
                    self.last_log_time = now

                return

            self.get_logger().info(
                f'Found ego vehicle: {ego.type_id}'
            )

    def update_camera(self, snapshot, world):
        # Runs on CARLA's callback thread. Read the pose from this exact frame
        # and send the camera transform before the next simulation tick. Never
        # advance the world here: the interface remains its only tick owner.
        with self.camera_lock:
            if (world is not self.world or self.ego is None or self.spectator is None
                    or snapshot.frame == self.last_frame or self.connection_failed):
                return
            actor = snapshot.find(self.ego.id)
            if actor is None:
                self.ego = None
                return
            self.last_frame = snapshot.frame
            tf = actor.get_transform()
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

            try:
                self.spectator.set_transform(camera_transform)
            except RuntimeError:
                self.connection_failed = True

    def destroy_node(self):
        self.timer.cancel()
        self.disconnect()
        return super().destroy_node()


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
