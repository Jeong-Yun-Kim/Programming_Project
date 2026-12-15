"""Independent, read-only ROS 2 / CARLA presentation viewer."""

import json
import math
import os
from pathlib import Path
import signal
import threading
import time

from ament_index_python.packages import get_package_share_directory
from autoware_perception_msgs.msg import (
    PredictedObjects, TrafficLightElement, TrafficLightGroupArray)
from autoware_planning_msgs.msg import Trajectory
from autoware_vehicle_msgs.msg import Engage, SteeringReport
from geometry_msgs.msg import AccelWithCovarianceStamped
from nav_msgs.msg import Odometry
from project_support.demo_hud_carla import CarlaViewer
from project_support.demo_hud_data import HudData, load_assets, yaw_of
import rclpy
from rclpy.executors import ExternalShutdownException, SingleThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rclpy.signals import SignalHandlerOptions
from std_msgs.msg import String
import yaml


def load_config(path):
    with Path(path).expanduser().open() as stream:
        config = yaml.safe_load(stream)
    for section in ('window', 'camera', 'hud', 'layout', 'world_overlay',
                    'theme', 'recording', 'reference', 'topics'):
        if not isinstance(config.get(section), dict):
            raise ValueError(f'Missing configuration section: {section}')
    checks = [(config['window']['width'], 640, 7680), (config['window']['height'], 360, 4320),
              (config['window']['fps'], 1, 60), (config['camera']['width'], 320, 3840),
              (config['camera']['height'], 180, 2160), (config['camera']['fov'], 10, 150),
              (config['camera']['sensor_tick'], 0.03, 1), (config['hud']['stale_s'], 0.2, 10),
              (config['layout']['panel_width'], 340, 450), (config['layout']['margin'], 10, 40),
              (config['layout']['row_height'], 38, 48), (config['layout']['font_size'], 20, 30),
              (config['layout']['title_size'], 16, 22), (config['theme']['opacity'], 0.1, 1),
              (config['world_overlay']['interval_s'], 0.25, 5),
              (config['world_overlay']['lifetime_s'], 0.1, 2),
              (config['world_overlay']['max_segments'], 1, 100),
              (config['world_overlay']['radius_m'], 5, 100), (config['recording']['fps'], 1, 30)]
    if any(not isinstance(v, (int, float)) or not math.isfinite(v) or not low <= v <= high
           for v, low, high in checks):
        raise ValueError('HUD configuration has an out-of-range layout/performance value')
    return config


class DemoHudNode(Node):
    """Subscriptions only. No control publisher, service client or simulation timer."""

    def __init__(self):
        super().__init__('demo_hud', enable_rosout=False, start_parameter_services=False)
        share = Path(get_package_share_directory('project_support'))
        self.declare_parameter('config_file', str(share / 'config/demo_hud.yaml'))
        self.declare_parameter('project_root', str(Path.home() / 'Programming_Project'))
        self.root = Path(self.get_parameter('project_root').value).expanduser().resolve()
        self.config = load_config(self.get_parameter('config_file').value)
        self.data = HudData(self.config, load_assets(self.config, self.root))
        self.recovery_after = 0.0
        for error in self.data.assets['errors']:
            self.get_logger().warning(error)
        live = QoSProfile(depth=20, reliability=ReliabilityPolicy.BEST_EFFORT)
        event = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        topics = self.config['topics']
        subscriptions = [
            (Odometry, 'odometry', self.on_odometry, live),
            (Trajectory, 'trajectory', self.on_trajectory, live),
            (AccelWithCovarianceStamped, 'acceleration',
             lambda m: self.data.put('acceleration', float(m.accel.accel.linear.x)), live),
            (SteeringReport, 'steering',
             lambda m: self.data.put('steering', float(m.steering_tire_angle)), live),
            (Engage, 'engage', lambda m: self.data.put('engage', m.engage), event),
            (String, 'parking', lambda m: self.data.parking_event(m.data), event),
            (String, 'log_event', self.on_event, event),
            (String, 'logger_ack', lambda m: self.on_json('logger_ack', m), event),
            (String, 'signal_status', lambda m: self.on_json('signal_status', m), event),
            (String, 'object_status', lambda m: self.on_json('object_status', m), event),
            (String, 'nmpc_context', lambda m: self.on_json('nmpc_context', m), live),
            (TrafficLightGroupArray, 'signals', self.on_signals, live),
            (PredictedObjects, 'objects', self.on_objects, live),
        ]
        for msg_type, name, callback, qos in subscriptions:
            self.create_subscription(msg_type, topics[name], callback, qos)

    def on_json(self, key, msg):
        try:
            value = json.loads(msg.data)
            if isinstance(value, dict):
                self.data.put(key, value)
        except (TypeError, ValueError):
            pass

    def on_event(self, msg):
        try:
            event = json.loads(msg.data)
            if isinstance(event, dict):
                self.data.log_event(event)
        except (TypeError, ValueError):
            pass

    def recover_metadata(self):
        """Late join: read only the live ack's matching local run sidecar, outside ROS."""
        now = time.monotonic()
        if now < self.recovery_after:
            return
        self.recovery_after = now + 1
        # Engage/parking are latched events, not guaranteed periodic measurements.
        # DDS publisher presence lets us retain events without trusting dead owners.
        for name in ('engage', 'parking'):
            self.data.put(name + '_alive', self.count_publishers(self.config['topics'][name]) > 0)
        with self.data.lock:
            ack = self.data._fresh('logger_ack', now) or {}
            token = self.data.session
            if self.data.metadata or not token or ack.get('token') != token or not ack.get('csv'):
                return
        path = Path(ack['csv']).expanduser().with_suffix('.json').resolve()
        if not path.is_relative_to(
                self.root / 'results') and not path.is_relative_to(self.root / 'logs'):
            return
        try:
            metadata = json.loads(path.read_text())
        except (OSError, ValueError):
            return
        if metadata.get('token') == token:
            with self.data.lock:
                if self.data.session == token:
                    self.data.metadata = metadata

    def on_odometry(self, msg):
        if msg.header.frame_id != 'map':
            return
        pose = msg.pose.pose
        stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        self.data.odometry((pose.position.x, pose.position.y, yaw_of(pose.orientation)),
                           msg.twist.twist.linear.x, stamp)

    def on_trajectory(self, msg):
        if msg.header.frame_id != 'map':
            return
        points = [{'x': p.pose.position.x, 'y': p.pose.position.y, 'z': p.pose.position.z,
                   'yaw': yaw_of(p.pose.orientation), 'speed': p.longitudinal_velocity_mps}
                  for p in msg.points]
        self.data.put('trajectory', points)

    def on_signals(self, msg):
        names = {TrafficLightElement.RED: 'RED', TrafficLightElement.AMBER: 'AMBER',
                 TrafficLightElement.GREEN: 'GREEN'}
        states = {}
        for group in msg.traffic_light_groups:
            colors = {names[e.color] for e in group.elements
                      if e.color in names and e.confidence > 0
                      and e.status == TrafficLightElement.SOLID_ON}
            # Conflicting elements are ambiguous, never choose a convenient GREEN.
            states[group.traffic_light_group_id] = next(
                iter(colors)) if len(colors) == 1 else 'UNKNOWN'
        self.data.put('signals', states)

    def on_objects(self, msg):
        if msg.header.frame_id != 'map':
            return
        objects = []
        for obj in msg.objects:
            p = obj.kinematics.initial_pose_with_covariance.pose
            objects.append({'x': p.position.x, 'y': p.position.y, 'yaw': yaw_of(
                p.orientation), 'uuid': bytes(obj.object_id.uuid).hex()})
        self.data.put('objects', objects)


def main(args=None):
    # Pygame display stays on the main thread; ROS and CARLA each have a worker.
    import pygame
    from project_support.demo_hud_render import CaptureWriter, HudRenderer

    stop = threading.Event()
    old_handlers = {s: signal.getsignal(s) for s in (signal.SIGINT, signal.SIGTERM)}
    for signum in old_handlers:
        signal.signal(signum, lambda signum, frame: stop.set())
    node = executor = worker = renderer = writer = ros_thread = None
    rclpy.init(args=args, signal_handler_options=SignalHandlerOptions.NO)
    try:
        node = DemoHudNode()
        renderer = HudRenderer(node.config)
        executor = SingleThreadedExecutor()
        executor.add_node(node)

        def spin():
            try:
                executor.spin()
            except ExternalShutdownException:
                stop.set()

        ros_thread = threading.Thread(target=spin, name='demo-hud-ros')
        ros_thread.start()
        worker = CarlaViewer(node.config, node.data, node.get_logger().info)
        worker.start()
        directory = Path(node.config['recording']['directory']).expanduser()
        directory = directory if directory.is_absolute() else node.root / directory
        writer = CaptureWriter(directory)
        writer.start()
        clock = pygame.time.Clock()
        last_snapshot = last_recording = 0.0
        report_frames = os.environ.get('FINAL_DEMO_HUD_HEARTBEAT') == '1'
        last_report = 0.0
        snapshot = node.data.snapshot()
        while rclpy.ok() and not stop.is_set():
            capture = False
            for event in pygame.event.get():
                if event.type == pygame.QUIT or (
                        event.type == pygame.KEYDOWN and event.key == pygame.K_ESCAPE):
                    stop.set()
                if event.type != pygame.KEYDOWN:
                    continue
                if event.key == pygame.K_F1:
                    renderer.enabled = not renderer.enabled
                elif event.key == pygame.K_F2:
                    renderer.minimal = not renderer.minimal
                elif event.key == pygame.K_F3:
                    worker.next_view()
                elif event.key == pygame.K_F4:
                    worker.toggle_overlay()
                elif event.key == pygame.K_F5:
                    renderer.minimap = not renderer.minimap
                elif event.key == pygame.K_F9:
                    capture = True
            now = time.monotonic()
            if now - last_snapshot >= 0.1:
                node.recover_metadata()
                snapshot = node.data.snapshot()
                worker.submit(snapshot)
                last_snapshot = now
            surface = renderer.render(snapshot, worker.frames.get(),
                                      worker.VIEWS[worker.active_view], worker.overlay,
                                      clock.get_fps())
            if report_frames and now - last_report >= 1.0:
                # This key identifies the camera image just displayed by pygame.
                key = renderer.camera_key
                print('HUD_FRAME ' + json.dumps({
                    'monotonic': now, 'frame': key[1] if key else None,
                    'age_s': time.monotonic() - key[0] if key else None,
                    'phase': snapshot['phase'], 'controller': snapshot['controller'],
                    'fps': clock.get_fps(),
                }), flush=True)
                last_report = now
            if capture:
                writer.capture(surface)
                renderer.notice, renderer.notice_until = 'Screenshot queued: ' + \
                    str(directory), now + 3
            if node.config['recording']['enabled'] and now - \
                    last_recording >= 1 / node.config['recording']['fps']:
                writer.capture(surface, 'frame')
                last_recording = now
            if writer.error:
                renderer.notice, renderer.notice_until = 'Capture error: ' + writer.error, now + 3
            clock.tick(node.config['window']['fps'])
    finally:
        if worker:
            worker.close()
        if executor:
            executor.shutdown()
        if ros_thread:
            ros_thread.join()
        if writer:
            writer.close()
        if renderer:
            renderer.close()
        if node:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
        for signum, handler in old_handlers.items():
            signal.signal(signum, handler)


if __name__ == '__main__':
    main()
