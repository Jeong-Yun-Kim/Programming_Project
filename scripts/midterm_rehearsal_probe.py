#!/usr/bin/env python3
"""Read-only clean-session preflight and independent ROS/CARLA timing evidence."""
import argparse
from datetime import datetime, timezone
import json
from pathlib import Path
import signal
import threading
import time

from autoware_planning_msgs.msg import Trajectory
import carla
from nav_msgs.msg import Odometry
import psutil
import rclpy
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import String

ROOT = Path(__file__).resolve().parents[1]
TOPICS = {'state': '/localization/kinematic_state', 'trajectory': '/planning/trajectory',
          'nmpc': '/project/nmpc/active/control_cmd', 'context': '/project/nmpc/context',
          'actuation': '/control/command/actuation_cmd',
          'auto': '/trajectory_follower/control_cmd'}


def processes():
    """Inventory relevant processes, retaining executable and start time for ownership."""
    out = []
    fields = ['pid', 'ppid', 'uids', 'exe', 'cmdline', 'create_time', 'status']
    for p in psutil.process_iter(fields):
        try:
            d = p.info
            cmd = d['cmdline'] or []
            # Do not match a shell's embedded script text or this diagnostic itself.
            if not cmd or Path(cmd[0]).name in ('bash', 'sh', 'timeout'):
                continue
            selected = any(s in ' '.join(cmd[:2]) for s in (
                'CarlaUE4-Linux-Shipping', 'autoware_raw_vehicle', 'component_container',
                'nmpc_road', 'nmpc_active', 'run_nmpc', 'baseline_manager',
                'demo_hud', 'autoware_carla_interface', 'carla_state_publisher'))
            if selected and p.pid != psutil.Process().pid:
                d['uids'] = list(d['uids']) if d['uids'] else None
                d['cpu_times'] = list(p.cpu_times())
                d['memory_rss'] = p.memory_info().rss
                out.append(d)
        except (psutil.NoSuchProcess, psutil.AccessDenied):
            continue
    return out


def pose(t):
    """Serialize physical CARLA axes without coordinate conversion."""
    return {'x': t.location.x, 'y': t.location.y, 'z': t.location.z,
            'pitch': t.rotation.pitch, 'yaw': t.rotation.yaw, 'roll': t.rotation.roll}


def inventory(world):
    """Capture every actor including sensors and stationary props."""
    result = []
    for a in world.get_actors():
        try:
            result.append({'id': a.id, 'type': a.type_id,
                           'role': a.attributes.get('role_name', ''),
                           'parent': a.parent.id if a.parent else None,
                           'pose': pose(a.get_transform())})
        except RuntimeError:
            pass
    return result


class Probe(Node):
    """Subscriptions and graph inspection only; no application publisher or service client."""

    def __init__(self):
        """Subscribe to existing state and status streams only."""
        super().__init__('midterm_rehearsal_probe', enable_rosout=False,
                         start_parameter_services=False,
                         parameter_overrides=[Parameter('use_sim_time', value=True)])
        self.values = {}
        live = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
        for key, kind in [('state', Odometry), ('trajectory', Trajectory)]:
            self.create_subscription(kind, TOPICS[key], lambda m, k=key: self.receive(k, m), live)
        event = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        for topic in ['/parking/status', '/project/nmpc/road_owner/status']:
            self.create_subscription(
                String, topic, lambda m, k=topic: self.values.update({k: m.data}), event)

    def receive(self, key, message):
        """Keep the last callback's receipt, header and interval independently."""
        now = time.monotonic()
        previous = self.values.get(key, {})
        stamp = message.header.stamp.sec + message.header.stamp.nanosec * 1e-9
        self.values[key] = {'stamp': stamp, 'receipt': now, 'receipt_epoch': time.time(),
                            'callback_ros': self.get_clock().now().nanoseconds * 1e-9,
                            'interval': now - previous.get('receipt', now)}

    def graph(self):
        """Capture discovered endpoints without creating command publishers."""
        return {'nodes': self.get_node_names_and_namespaces(), 'publishers': {
            key: [{'node': p.node_namespace.rstrip('/') + '/' + p.node_name,
                   'qos': str(p.qos_profile)} for p in self.get_publishers_info_by_topic(topic)]
            for key, topic in TOPICS.items()}}


def main():
    """Fail closed before stack, or record passive samples until SIGINT/stop file."""
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('mode', choices=['preflight', 'observe'])
    parser.add_argument('--output', type=Path, default=ROOT / 'results/midterm_demo')
    args = parser.parse_args()
    stamp = datetime.now(timezone.utc).strftime('%Y%m%dT%H%M%S_%fZ')
    folder = args.output / (args.mode + '_' + stamp)
    folder.mkdir(parents=True, exist_ok=False)
    print(folder, flush=True)
    rclpy.init()
    node = Probe()
    stop = threading.Event()
    signal.signal(signal.SIGINT, lambda *_: stop.set())
    signal.signal(signal.SIGTERM, lambda *_: stop.set())
    client = carla.Client('127.0.0.1', 2000)
    client.set_timeout(2.)
    try:
        world = client.get_world()
        actors = inventory(world)
        (folder / 'initial_actors.json').write_text(json.dumps(actors, indent=2))
        initial = {'world_id': world.id, 'map': world.get_map().name,
                   'weather': str(world.get_weather()), 'processes': processes()}
        (folder / 'initial.json').write_text(json.dumps(initial, indent=2))
        until = time.monotonic() + 3
        while time.monotonic() < until:
            rclpy.spin_once(node, timeout_sec=.05)
        if args.mode == 'preflight':
            servers = [p for p in initial['processes']
                       if 'CarlaUE4-Linux-Shipping' in (p['exe'] or '')]
            sockets = [c for c in psutil.net_connections('tcp')
                       if c.laddr.port == 2000 and c.status == 'LISTEN']
            graph = node.graph()
            extra_nodes = [n for n in graph['nodes'] if n[0] != 'midterm_rehearsal_probe'
                           and not n[0].startswith('_ros2cli_daemon_')]
            forbidden_actors = [
                a for a in actors
                if a['type'].startswith(('vehicle.', 'sensor.', 'static.prop.'))
                or a['role'].startswith(('parking_', 'npc_validation', 'demo_hud'))]
            other_processes = [p for p in initial['processes'] if p not in servers]
            expected = Path.home() / 'carla/CarlaUE4/Binaries/Linux/CarlaUE4-Linux-Shipping'
            checks = {
                'one_expected_server': len(servers) == 1 and servers[0]['exe'] == str(expected),
                'one_expected_port_owner': (len(sockets) == 1 and len(servers) == 1
                                            and sockets[0].pid == servers[0]['pid']),
                'no_old_actors': not forbidden_actors,
                'no_old_processes': not other_processes,
                'no_old_nodes': not extra_nodes,
                'no_publishers': not any(graph['publishers'].values())}
            report = {'status': 'PASS' if all(checks.values()) else 'FAIL', 'checks': checks,
                      'actors': forbidden_actors, 'processes': other_processes, 'graph': graph}
            (folder / 'report.json').write_text(json.dumps(report, indent=2))
            print(json.dumps(report), flush=True)
            return 0 if all(checks.values()) else 2
        graph = {}
        last_inventory = last_sample = 0.
        vehicles = []
        with (folder / 'samples.jsonl').open('x') as stream, \
                (folder / 'inventory.jsonl').open('x') as ledger:
            while not stop.is_set() and not (folder / 'stop').exists():
                rclpy.spin_once(node, timeout_sec=.01)
                wall = time.monotonic()
                if wall - last_inventory > 2:
                    graph = node.graph()
                    vehicles = list(world.get_actors().filter('vehicle.*'))
                    ledger.write(json.dumps({'epoch': time.time(), 'actors': inventory(world),
                                             'processes': processes(), 'graph': graph}) + '\n')
                    ledger.flush()
                    last_inventory = wall
                if wall - last_sample < .05:
                    continue
                last_sample = wall
                ros = node.get_clock().now().nanoseconds * 1e-9
                row = {'epoch': time.time(), 'wall': wall, 'ros': ros,
                       'load': list(psutil.getloadavg()),
                       'topics': {k: dict(v, receipt_age=wall-v['receipt'],
                                          header_age=ros-v['stamp'])
                                  for k, v in node.values.items() if isinstance(v, dict)},
                       'states': {k: v for k, v in node.values.items() if isinstance(v, str)}}
                try:
                    snap = world.get_snapshot()
                    row.update(frame=snap.frame, elapsed=snap.timestamp.elapsed_seconds)
                    row['vehicles'] = [{'id': a.id, 'pose': pose(state.get_transform()),
                                        'speed': state.get_velocity().length()} for a in vehicles
                                       if (state := snap.find(a.id)) is not None]
                except RuntimeError as exc:
                    row['carla_error'] = str(exc)
                stream.write(json.dumps(row)+'\n')
                stream.flush()
        return 0
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    raise SystemExit(main())
