#!/usr/bin/env python3
"""Discover and observe planning stages, without control, route or CARLA mutation."""
import argparse
from datetime import datetime, timezone
import json
from pathlib import Path
import time

import rclpy
from rclpy.node import Node
from rclpy.parameter import Parameter, parameter_value_to_python
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rosidl_runtime_py.utilities import get_message
from rosidl_runtime_py.convert import message_to_ordereddict
from composition_interfaces.srv import ListNodes
from rcl_interfaces.srv import GetParameters
from autoware_planning_msgs.msg import LaneletRoute
from autoware_vehicle_msgs.msg import Engage
from nav_msgs.msg import Odometry
from std_msgs.msg import String

from main_mission_diagnostics import trajectory_snapshot
from main_mission_speed import CONTAINER, TARGET

STAGES = ('behavior_path_planner', 'behavior_velocity_planner', 'elastic_band_smoother',
          'path_optimizer', 'motion_velocity_planner', 'scenario_selector',
          'velocity_smoother', 'planning_validator')


class PipelineProbe(Node):
    def __init__(self, folder):
        super().__init__('main_trajectory_readonly_probe', enable_rosout=False,
                         start_parameter_services=False,
                         parameter_overrides=[Parameter('use_sim_time', value=True)])
        self.folder, self.latest, self.received, self.counts = folder, {}, {}, {}
        self.topics, self.graph, self.owned_subscriptions = {}, {}, []
        self.drive_context = dict(engaged=None, ego_speed_mps=None, route_uuid=None, parking_phase=None)
        self.component, self.parameters, self.pending = None, None, {}
        self.samples = (folder/'samples.jsonl').open('w')
        self.events = (folder/'receipts.jsonl').open('w')
        self.graphs = (folder/'graph_events.jsonl').open('w')
        self.processing = (folder/'processing.jsonl').open('w')
        self.processing_topics = set()
        self.list_client = self.create_client(ListNodes, CONTAINER+'/list_nodes')
        self.param_client = self.create_client(GetParameters, TARGET+'/get_parameters')
        qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(LaneletRoute, '/planning/mission_planning/route',
            lambda m: self.drive_context.update(route_uuid=bytes(m.uuid.uuid).hex()), qos)
        self.create_subscription(Engage, '/api/autoware/get/engage',
            lambda m: self.drive_context.update(engaged=m.engage), qos)
        self.create_subscription(Odometry, '/localization/kinematic_state',
            lambda m: self.drive_context.update(ego_speed_mps=m.twist.twist.linear.x), 1)
        self.create_subscription(String, '/parking/status',
            lambda m: self.drive_context.update(parking_phase=m.data), qos)

    def receive(self, topic, message):
        wall, ros = time.monotonic(), self.get_clock().now().nanoseconds*1e-9
        self.counts[topic] = self.counts.get(topic, 0)+1
        self.latest[topic], self.received[topic] = message, wall
        self.events.write(json.dumps(dict(topic=topic, ros_time_s=ros, wall_s=wall,
            **trajectory_snapshot(message, wall, ros, wall)))+'\n')

    def discover(self):
        graph = {}
        for name, ns in self.get_node_names_and_namespaces():
            if name not in STAGES:
                continue
            pubs = self.get_publisher_names_and_types_by_node(name, ns)
            graph[ns.rstrip('/')+'/'+name] = dict(publishers=pubs,
                subscriptions=self.get_subscriber_names_and_types_by_node(name, ns))
            for topic, types in pubs:
                if (topic.endswith('/processing_time_ms') or topic.endswith('/processing_time_ms_diag')) and topic not in self.processing_topics:
                    self.processing_topics.add(topic)
                    self.owned_subscriptions.append(self.create_subscription(get_message(types[0]), topic,
                        lambda msg, key=topic: self.processing.write(json.dumps(dict(topic=key,
                            wall_s=time.monotonic(), data=message_to_ordereddict(msg)))+'\n'), 10))
                if ('/debug/' in topic or '/path_candidate/' in topic or '/path_reference/' in topic
                        or not any(t.rsplit('/', 1)[-1] in ('Trajectory', 'Path', 'PathWithLaneId') for t in types)):
                    continue
                if topic not in self.topics:
                    self.topics[topic] = name
                    qos = QoSProfile(depth=10, reliability=ReliabilityPolicy.BEST_EFFORT)
                    self.owned_subscriptions.append(self.create_subscription(get_message(types[0]), topic,
                        lambda msg, key=topic: self.receive(key, msg), qos))
        if graph != self.graph:
            self.graph = graph
            self.graphs.write(json.dumps(dict(wall_s=time.monotonic(), nodes=graph))+'\n')
            self.graphs.flush()
        self.count_publishers_cache = {t: self.count_publishers(t) for t in self.topics}
        for key, client, request in [
            ('component', self.list_client, ListNodes.Request()),
            ('parameters', self.param_client, GetParameters.Request(names=['max_vel', 'use_sim_time']))]:
            future = self.pending.get(key)
            if future and future.done():
                response = future.result()
                if key == 'component':
                    self.component = dict(nodes=list(response.full_node_names), ids=list(response.unique_ids))
                else:
                    self.parameters = dict(zip(request.names, map(parameter_value_to_python, response.values)))
                del self.pending[key]
            if key not in self.pending and client.service_is_ready():
                self.pending[key] = client.call_async(request)

    def snapshot(self):
        wall, ros = time.monotonic(), self.get_clock().now().nanoseconds*1e-9
        self.samples.write(json.dumps(dict(wall_s=wall, ros_time_s=ros, **self.drive_context,
            component=self.component, parameters=self.parameters,
            stages={topic: dict(stage=self.topics[topic], count=self.counts.get(topic, 0),
                **trajectory_snapshot(self.latest.get(topic), self.received.get(topic), ros, wall,
                                      self.count_publishers_cache.get(topic))) for topic in self.topics}))+'\n')
        self.samples.flush()
        self.events.flush()
        self.processing.flush()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output-dir', type=Path, required=True)
    parser.add_argument('--seconds', type=float, default=60.)
    args = parser.parse_args()
    folder = args.output_dir/datetime.now(timezone.utc).strftime('probe_%Y%m%dT%H%M%S_%fZ')
    folder.mkdir(parents=True, exist_ok=False)
    print('PROBE EVIDENCE', folder, flush=True)
    rclpy.init()
    node = PipelineProbe(folder)
    deadline, discovery, sample = time.monotonic()+args.seconds, 0., 0.
    try:
        while rclpy.ok() and time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=.02)
            wall = time.monotonic()
            if wall >= discovery:
                node.discover()
                discovery = wall+1.
            if wall >= sample:
                node.snapshot()
                sample = wall+.2
    finally:
        node.samples.close()
        node.events.close()
        node.graphs.close()
        node.processing.close()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
