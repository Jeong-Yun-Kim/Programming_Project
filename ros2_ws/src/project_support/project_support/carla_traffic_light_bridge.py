"""Read-only CARLA to installed Autoware TrafficLightGroupArray bridge."""
import json
import math
from pathlib import Path
import time

import yaml
import rclpy
from rclpy.node import Node
from rclpy.clock import Clock, ClockType
from rclpy.qos import QoSProfile, DurabilityPolicy
from rcl_interfaces.srv import GetParameters
from std_msgs.msg import String
from autoware_perception_msgs.msg import TrafficLightGroupArray, TrafficLightGroup, TrafficLightElement
from project_support.traffic_signal_mapping import verify_mapping, sha256

TOPIC = '/perception/traffic_light_recognition/traffic_signals'


def convert_state(state):
    """Use the installed message constants, including UNKNOWN for Off."""
    element = TrafficLightElement()
    name = str(state).rsplit('.', 1)[-1]
    colors = {'Red': element.RED, 'Yellow': element.AMBER, 'Green': element.GREEN}
    element.color = colors.get(name, element.UNKNOWN)
    element.shape = element.CIRCLE
    element.status = element.SOLID_ON if name in colors else element.UNKNOWN
    element.confidence = 1.0 if name in colors else 0.0
    return element


def make_message(signals, states, stamp):
    message = TrafficLightGroupArray()
    message.stamp = stamp
    for signal in signals:
        group = TrafficLightGroup()
        group.traffic_light_group_id = signal['publish_id']
        group.elements = [convert_state(states[signal['opendrive_id']])]
        message.traffic_light_groups.append(group)
    return message


def discover(world, document):
    if world.get_map().name.rsplit('/', 1)[-1] != 'Town05':
        raise ValueError('Expected Town05')
    actors = {}
    lights = world.get_actors().filter('traffic.traffic_light*')
    for signal in document['signals']:
        oid = signal['opendrive_id']
        matches = [a for a in lights if str(a.get_opendrive_id()) == oid]
        if len(matches) != 1:
            raise ValueError(f'{oid}: expected one CARLA actor, found {len(matches)}')
        actor = matches[0]
        stop = signal['carla_stop_pose']
        good = []
        for waypoint in actor.get_stop_waypoints():
            p = waypoint.transform
            angle = abs((-math.radians(p.rotation.yaw)-stop['yaw']+math.pi) % (2*math.pi)-math.pi)
            if (waypoint.road_id == stop['road_id'] and waypoint.lane_id == stop['lane_id']
                    and waypoint.section_id == stop['section_id']
                    and math.hypot(p.location.x-stop['x'], -p.location.y-stop['y']) < .5
                    and angle < math.radians(10)):
                good.append(waypoint)
        if len(good) != 1:
            raise ValueError(f'{oid}: live stop waypoint differs from mapping evidence')
        actors[oid] = actor
    return actors


class TrafficLightBridge(Node):
    def __init__(self):
        super().__init__('carla_traffic_light_bridge')
        for key, value in {'mapping_file': '', 'host': 'localhost', 'port': 2000}.items():
            self.declare_parameter(key, value)
        self.document = yaml.safe_load(Path(self.get_parameter('mapping_file').value).read_text())
        verify_mapping(self.document, self.document['map_path'])
        self.publisher = self.create_publisher(TrafficLightGroupArray, TOPIC, 1)
        self.status = self.create_publisher(String, '/traffic_signal_bridge/status',
            QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.map_client = self.create_client(GetParameters, '/map/lanelet2_map_loader/get_parameters')
        self.future = None
        self.map_ok = False
        self.world = None
        self.actors = {}
        self.last_frame = None
        self.last_frame_wall = time.monotonic()
        self.last_report = 0.
        self.last_map_check = 0.
        self.timer = self.create_timer(.1, self.tick, clock=Clock(clock_type=ClockType.STEADY_TIME))

    def active_map_ok(self):
        # Recheck periodically, including after map-loader/world restarts.
        if self.future is not None and self.future.done():
            response = self.future.result()
            self.future = None
            path = response.values[0].string_value if response and response.values else ''
            self.map_ok = False
            self.map_ok = bool(path) and sha256(path) == self.document['map_sha256']
            if not self.map_ok:
                raise ValueError('Active Autoware map does not match traffic-signal mapping')
        if self.future is None and time.monotonic()-self.last_map_check > 2:
            self.last_map_check = time.monotonic()
            if not self.map_client.service_is_ready():
                self.map_ok = False
            else:
                self.future = self.map_client.call_async(GetParameters.Request(names=['lanelet2_map_path']))
        if self.future is not None and time.monotonic()-self.last_map_check > 3:
            self.map_ok = False
            self.future.cancel()
            self.future = None
        return self.map_ok

    def report(self, ready, **details):
        if time.monotonic()-self.last_report < 1:
            return
        self.last_report = time.monotonic()
        payload = dict(ready=ready, **details)
        self.status.publish(String(data=json.dumps(payload)))
        if not ready:
            self.get_logger().warning(str(details))

    def tick(self):
        try:
            if not self.active_map_ok():
                self.report(False, reason='Waiting for matching active map loader')
                return
            if self.world is None:
                import carla
                self.client = carla.Client(self.get_parameter('host').value, self.get_parameter('port').value)
                self.client.set_timeout(1.)
                self.world = self.client.get_world()
                self.actors = discover(self.world, self.document)
            world = self.client.get_world()
            if world.id != self.world.id:
                self.world = None
                self.map_ok = False
                raise RuntimeError('World changed; rediscovering signal actors')
            snapshot = world.get_snapshot()
            if snapshot.frame != self.last_frame:
                self.last_frame, self.last_frame_wall = snapshot.frame, time.monotonic()
            if time.monotonic()-self.last_frame_wall > .5:
                raise RuntimeError('CARLA snapshot is stale; withholding signals')
            now = self.get_clock().now()
            if now.nanoseconds <= 0:
                self.report(False, reason='Waiting for simulation clock')
                return
            # A second publisher could intermittently overwrite RED with GREEN.
            if self.count_publishers(TOPIC) != 1:
                raise RuntimeError('Competing traffic-signal publisher; refusing ambiguous stream')
            states = {oid: actor.get_state() for oid, actor in self.actors.items()}
            self.publisher.publish(make_message(self.document['signals'], states, now.to_msg()))
            self.report(True, signals=[dict(opendrive_id=s['opendrive_id'],
                actor_id=self.actors[s['opendrive_id']].id, publish_id=s['publish_id'],
                state=str(states[s['opendrive_id']])) for s in self.document['signals']])
        except Exception as error:
            # Do NOT restamp cached GREEN/UNKNOWN on communication loss. Let the
            # planner's traffic-light timeout expire instead.
            self.world = None
            self.report(False, reason=str(error))


def main(args=None):
    rclpy.init(args=args)
    node = None
    try:
        node = TrafficLightBridge()
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        if node:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
