"""Opt-in CARLA truth bridge. Never commands vehicles or advances the world.

Schema checked with installed ROS interfaces. Pose is the actual bounding-box
center in map; twist/acceleration are expressed in the object's local frame,
as expected by Autoware. Prediction is constant measured world velocity (5 s).
"""
import copy
import json
import time
import uuid

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, DurabilityPolicy
from transforms3d.quaternions import quat2mat, mat2quat
from autoware_perception_msgs.msg import (
    PredictedObjects, PredictedObject, PredictedPath, ObjectClassification, Shape)
from autoware_carla_interface.modules.carla_utils import carla_rotation_to_ros_quaternion
from std_msgs.msg import String

TOPIC = '/perception/object_recognition/objects'


def object_uuid(world_id, actor_id):
    return list(uuid.uuid5(uuid.NAMESPACE_URL, f'carla:{world_id}:vehicle:{actor_id}').bytes)


def rotation_matrix(rotation):
    q = carla_rotation_to_ros_quaternion(rotation)
    return quat2mat([q.w, q.x, q.y, q.z])


def make_object(actor, snapshot, world_id):
    state = snapshot.find(actor.id)
    if state is None:
        return None
    transform = state.get_transform()
    bbox = actor.bounding_box
    # transform() modifies only this local copy of the bbox center.
    center = transform.transform(bbox.location)
    rotation = rotation_matrix(transform.rotation) @ rotation_matrix(bbox.rotation)
    q = mat2quat(rotation)
    message = PredictedObject()
    message.object_id.uuid = object_uuid(world_id, actor.id)
    message.existence_probability = 1.0
    message.classification = [ObjectClassification(label=ObjectClassification.CAR, probability=1.0)]
    k = message.kinematics
    pose = k.initial_pose_with_covariance.pose
    pose.position.x, pose.position.y, pose.position.z = center.x, -center.y, center.z
    pose.orientation.w, pose.orientation.x, pose.orientation.y, pose.orientation.z = map(float, q)
    velocity = state.get_velocity()
    acceleration = state.get_acceleration()
    angular = state.get_angular_velocity()
    world_velocity = np.array([velocity.x, -velocity.y, velocity.z])
    # Angular velocity is an axial vector; reflection reverses x/z signs.
    world_angular = np.radians([-angular.x, angular.y, -angular.z])
    offset = np.array([center.x-transform.location.x, -center.y+transform.location.y,
                       center.z-transform.location.z])
    world_velocity += np.cross(world_angular, offset)
    local_velocity = rotation.T @ world_velocity
    local_angular = rotation.T @ world_angular
    local_acceleration = rotation.T @ np.array([acceleration.x, -acceleration.y, acceleration.z])
    for target, values in [(k.initial_twist_with_covariance.twist.linear, local_velocity),
                           (k.initial_twist_with_covariance.twist.angular, local_angular),
                           (k.initial_acceleration_with_covariance.accel.linear, local_acceleration)]:
        target.x, target.y, target.z = map(float, values)
    message.shape.type = Shape.BOUNDING_BOX
    message.shape.dimensions.x = 2*bbox.extent.x
    message.shape.dimensions.y = 2*bbox.extent.y
    message.shape.dimensions.z = 2*bbox.extent.z
    prediction = PredictedPath(confidence=1.0)
    prediction.time_step.nanosec = 500_000_000
    for i in range(11):
        future = copy.deepcopy(pose)
        future.position.x += float(world_velocity[0])*i*.5
        future.position.y += float(world_velocity[1])*i*.5
        future.position.z += float(world_velocity[2])*i*.5
        prediction.path.append(future)
    k.predicted_paths = [prediction]
    return message


class GroundTruthObjects(Node):
    def __init__(self):
        super().__init__('carla_ground_truth_objects')
        for key, value in dict(host='localhost', port=2000, radius_m=100.0).items():
            self.declare_parameter(key, value)
        self.publisher = self.create_publisher(PredictedObjects, TOPIC, 1)
        self.status = self.create_publisher(String, '/ground_truth_objects/status',
            QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.world = None
        self.last_frame = None
        self.last_frame_wall = self.last_report = 0.0
        self.timer = self.create_timer(.1, self.tick)

    def tick(self):
        try:
            if self.world is None:
                import carla
                self.client = carla.Client(self.get_parameter('host').value, self.get_parameter('port').value)
                self.client.set_timeout(1.0)
                self.world = self.client.get_world()
            if self.client.get_world().id != self.world.id:
                raise RuntimeError('World changed')
            snapshot = self.world.get_snapshot()
            if snapshot.frame != self.last_frame:
                self.last_frame = snapshot.frame
                self.last_frame_wall = time.monotonic()
            if not snapshot.frame or time.monotonic()-self.last_frame_wall > .5:
                raise RuntimeError('CARLA snapshot stale')
            if self.count_publishers(TOPIC) != 1:
                raise RuntimeError('Competing object publisher: disable dummy objects in NPC mode')
            vehicles = sorted(self.world.get_actors().filter('vehicle.*'), key=lambda a: a.id)
            egos = [a for a in vehicles if a.attributes.get('role_name') == 'ego_vehicle']
            if len(egos) != 1 or snapshot.find(egos[0].id) is None:
                raise RuntimeError('Expected exactly one ego_vehicle')
            origin = snapshot.find(egos[0].id).get_transform().location
            message = PredictedObjects()
            # CARLA interface GameTime is relative to its start, NOT world elapsed_seconds.
            message.header.stamp = self.get_clock().now().to_msg()
            message.header.frame_id = 'map'
            identities = []
            for actor in vehicles:
                state = snapshot.find(actor.id)
                if actor.id == egos[0].id or state is None:
                    continue
                if state.get_transform().location.distance(origin) > self.get_parameter('radius_m').value:
                    continue
                obj = make_object(actor, snapshot, self.world.id)
                message.objects.append(obj)
                identities.append(dict(actor_id=actor.id, role=actor.attributes.get('role_name'),
                    uuid=bytes(obj.object_id.uuid).hex()))
            self.publisher.publish(message)
            self.report(True, frame=snapshot.frame, actors=identities, publishers=1,
                        subscribers=self.count_subscribers(TOPIC))
        except Exception as error:
            self.world = None
            # Never turn communication failure into a falsely clear road.
            self.report(False, reason=str(error))

    def report(self, ready, **data):
        if time.monotonic()-self.last_report < 1:
            return
        self.last_report = time.monotonic()
        self.status.publish(String(data=json.dumps(dict(ready=ready, **data))))
        if not ready:
            self.get_logger().warning(str(data))


def main(args=None):
    rclpy.init(args=args)
    node = GroundTruthObjects()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
