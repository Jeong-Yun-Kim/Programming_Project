import rclpy
from rclpy.node import Node

from autoware_perception_msgs.msg import PredictedObjects
from nav_msgs.msg import OccupancyGrid, Odometry
from sensor_msgs.msg import PointCloud2


class DummyPlanningInputs(Node):
    def __init__(self):
        super().__init__('dummy_planning_inputs')

        self.ego_x = 0.0
        self.ego_y = 0.0

        self.declare_parameter('publish_objects', True)
        self.objects_pub = self.create_publisher(
            PredictedObjects,
            '/perception/object_recognition/objects',
            10
        ) if self.get_parameter('publish_objects').value else None

        self.grid_pub = self.create_publisher(
            OccupancyGrid,
            '/perception/occupancy_grid_map/map',
            10
        )

        self.pointcloud_pub = self.create_publisher(
            PointCloud2,
            '/perception/obstacle_segmentation/pointcloud',
            10
        )

        self.create_subscription(
            Odometry,
            '/localization/kinematic_state',
            self.odometry_callback,
            10
        )

        self.timer = self.create_timer(0.1, self.publish_inputs)

        self.get_logger().info(
            'Dummy planning inputs started: '
            f'objects={self.objects_pub is not None}, occupancy grid + pointcloud @ 10 Hz'
        )

    def odometry_callback(self, msg):
        self.ego_x = msg.pose.pose.position.x
        self.ego_y = msg.pose.pose.position.y

    def publish_inputs(self):
        stamp = self.get_clock().now().to_msg()

        # Empty predicted objects
        if self.objects_pub is not None:
            objects = PredictedObjects()
            objects.header.stamp = stamp
            objects.header.frame_id = 'map'
            self.objects_pub.publish(objects)

        # Free occupancy grid centered around ego vehicle
        grid = OccupancyGrid()
        grid.header.stamp = stamp
        grid.header.frame_id = 'map'

        grid.info.resolution = 1.0
        grid.info.width = 200
        grid.info.height = 200

        grid.info.origin.position.x = self.ego_x - 100.0
        grid.info.origin.position.y = self.ego_y - 100.0
        grid.info.origin.position.z = 0.0
        grid.info.origin.orientation.w = 1.0

        grid.data = [0] * (grid.info.width * grid.info.height)

        self.grid_pub.publish(grid)

        # Empty obstacle pointcloud
        cloud = PointCloud2()
        cloud.header.stamp = stamp
        cloud.header.frame_id = 'map'
        cloud.height = 1
        cloud.width = 0
        cloud.is_dense = True
        cloud.data = b''

        self.pointcloud_pub.publish(cloud)


def main(args=None):
    rclpy.init(args=args)

    node = DummyPlanningInputs()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass

    node.destroy_node()

    if rclpy.ok():
        rclpy.shutdown()


if __name__ == '__main__':
    main()
