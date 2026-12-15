#!/usr/bin/env python3
"""
Read-only final-demo readiness gate: native stack started, mission not yet started.

PASS is always scoped to one explicit pre-start phase, never a general READY:

* ``--phase pre-route`` (default): no route. The planner publishes no
  trajectory before a route, so reference freshness is NOT measured; the
  report names the native gates that enforce it after the route (the
  manager's pre-engage ``trajectory_ready`` gate, then the Main 2 s stale
  watchdog).
* ``--phase ready``: a stationary preview route was set while disengaged
  (``final_demo_route.py set``). The actual ``/planning/trajectory`` is
  measured now with the native 2 s stale rule and the native
  ``BaselineManager.trajectory_ready`` predicate. The mission still clears and
  re-requests its own route, and re-checks freshness before engage.

This process creates no application publisher, service client, CARLA actor or
tick, and changes no setting or parameter. It makes a few CARLA RPCs on one
client and subscribes to small status streams only (no point cloud or map).

Usage (sourced ROS environment, e.g. ``source scripts/midterm_demo_env.sh``)::

    .venv/nmpc/bin/python scripts/final_demo_readiness.py --output <new.json> \
        [--phase pre-route|ready] [--preview-receipt preview.json] [--timeout 15]

Exit 0 only for PASS. Any failure writes the reasons to the JSON and exits 2.
"""
import argparse
import json
import math
import os
import sys
import time
from datetime import datetime, timezone
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(ROOT / 'scripts'), str(ROOT / 'ros2_ws/src/project_support')]
# Native contracts reused verbatim (both modules import only yaml/numpy).
from main_mission_speed import CONTAINER as _CONTAINER, TARGET as _SMOOTHER  # noqa: E402,I100,I201
from project_support.nmpc.road_control import (  # noqa: E402,I100,I201
    AUTO_TOPIC, HEARTBEAT_TOPIC, NMPC_TOPIC)

SCHEMA = 'final_demo_readiness/v1'
MODES = ('adaptive', 'fixed', 'stock')
PHASES = ('pre-route', 'ready')
SCOPES = ('parking', 'road', 'full')
OBSERVE_S = 3.0             # passive window of midterm_rehearsal_probe
CARLA_RPC_TIMEOUT_S = 2.0   # midterm_rehearsal_probe client timeout
# Native acceptance values reused verbatim; none is relaxed or tightened here.
STOPPED_MPS = 0.05          # main_full_mission.mission, BaselineManager, RoadOwnership.stopped
FRESH_S = 0.5               # BaselineManager odometry, RoadOwnership state/engage receipt
START_POSITION_M = 0.5      # BaselineManager reset acceptance
START_YAW_RAD = 0.05        # BaselineManager reset acceptance
SETTLED_ANGULAR = 0.1       # BaselineManager settle (CARLA angular velocity length)
CARLA_STEP_S = 0.05         # main_full_mission synchronous fixed_delta_seconds
GEAR_DRIVE = 2              # autoware_vehicle_msgs/GearReport.DRIVE
ROUTE_UNSET = 1             # autoware_adapi_v1_msgs/RouteState.UNSET
ROUTE_SET = 2               # autoware_adapi_v1_msgs/RouteState.SET
ROUTE_NAMES = {0: 'UNKNOWN', 1: 'UNSET', 2: 'SET', 3: 'ARRIVED', 4: 'CHANGING'}

SCENARIO_FILE = (ROOT / 'configs/generated/validation/candidate_0136_verified'
                 / 'autoware_validation_scenario.yaml')
SCENARIO = 'full_mission_01_validation'   # full_mission_signal.launch.py spawn scenario
EXPECTED_SERVER = Path.home() / 'carla/CarlaUE4/Binaries/Linux/CarlaUE4-Linux-Shipping'

STOCK_OBSERVER_TOPIC = '/project/nmpc/stock/control_cmd'
TOPICS = {
    'clock': '/clock', 'state': '/localization/kinematic_state',
    'applied': '/control/command/control_cmd',
    'gear': '/vehicle/status/gear_status', 'engage': '/api/autoware/get/engage',
    'route_state': '/api/routing/state', 'trajectory': '/planning/trajectory',
    'signals': '/perception/traffic_light_recognition/traffic_signals',
    'bridge': '/traffic_signal_bridge/status', 'road_owner': '/project/nmpc/road_owner/status',
    'parking': '/parking/status', 'route': '/planning/mission_planning/route',
}
# Exact owners: RoadOwnership.prepare / NMPCActiveNode.graph_ok contracts.
COMMON_OWNERS = {'/control/command/actuation_cmd': ['/autoware_raw_vehicle_cmd_converter'],
                 '/control/command/control_cmd': ['/vehicle_cmd_gate']}
MODE_OWNERS = {
    'nmpc_ready': {AUTO_TOPIC: ['/nmpc_road_gate'], HEARTBEAT_TOPIC: ['/nmpc_road_gate'],
                   STOCK_OBSERVER_TOPIC: ['/trajectory_follower']},
    'stock': {AUTO_TOPIC: ['/trajectory_follower'], STOCK_OBSERVER_TOPIC: []},
}
SINGLE_WRITER = ('/clock', '/localization/kinematic_state', '/vehicle/status/gear_status',
                 '/api/autoware/get/engage', '/api/routing/state', TOPICS['signals'])
# Written only by a running mission; run_nmpc_active refuses /autoware/engage writers.
MISSION_TOPICS = ('/autoware/engage', NMPC_TOPIC,
                  '/project/nmpc/context', '/carla/parking/control', '/parking/status',
                  '/experiment/log_event')
MISSION_NODES = ('/main_full_mission', '/baseline_manager', '/baseline_logger',
                 '/nmpc_road_controller', '/carla_traffic_light_test_controller',
                 '/strict_handoff_passive_audit')
CORE_NODES = ('/autoware_carla_interface', '/vehicle_cmd_gate',
              '/autoware_raw_vehicle_cmd_converter', '/trajectory_follower',
              '/carla_traffic_light_bridge')
PLANNING_NODES = (
    '/planning/mission_planning/mission_planner',
    '/planning/mission_planning/route_selector',
    '/planning/scenario_planning/scenario_selector',
    '/planning/scenario_planning/lane_driving/behavior_planning/behavior_path_planner',
    '/planning/scenario_planning/lane_driving/behavior_planning/behavior_velocity_planner',
    '/planning/scenario_planning/lane_driving/motion_planning/path_optimizer',
    '/planning/scenario_planning/lane_driving/motion_planning/motion_velocity_planner',
    '/planning/scenario_planning/velocity_smoother',
    '/planning/scenario_planning/velocity_smoother_container',
    '/planning/planning_validator',
)
COMMON_SERVICES = (
    '/api/routing/set_route_points', '/api/routing/clear_route',     # BaselineManager
    '/carla/steering_reset', '/carla/parking_mode',                  # manager, run_parking
    '/vehicle_cmd_gate/service/external_emergency_stop',             # goal brake, ownership
    '/autoware_carla_interface/get_parameters',                      # MainTelemetry.preflight
    _CONTAINER + '/list_nodes', _CONTAINER + '/load_node', _CONTAINER + '/unload_node',
    _SMOOTHER + '/list_parameters', _SMOOTHER + '/get_parameters',
    _SMOOTHER + '/set_parameters_atomically',                        # SmootherOverride
)
NMPC_SERVICES = ('/project/nmpc/road_owner/select',
                 '/vehicle_cmd_gate/service/clear_external_emergency_stop',
                 '/vehicle_cmd_gate/set_parameters_atomically', '/vehicle_cmd_gate/get_parameters')
INTERFACE_SENSORS = ('sensor.lidar.ray_cast', 'sensor.other.imu', 'sensor.other.gnss')
HUD_SENSORS = {'demo_hud_rgb': 'sensor.camera.rgb', 'demo_hud_collision': 'sensor.other.collision'}
HUD_ALLOWED_PUBLICATIONS = ('/parameter_events', '/rosout')
SELF_NODE = 'final_demo_readiness'
# Basenames only, so shell text that merely mentions a script is never matched.
MISSION_PROGRAMS = {
    'run_context_adaptive_nmpc.py', 'run_context_adaptive_nmpc.sh', 'run_nmpc_active.py',
    'run_nmpc_active.sh', 'run_parking.py', 'run_nmpc_parking.py', 'run_nmpc_parking.sh',
    'observe_nmpc_handoff.py', 'baseline_manager', 'baseline_logger',
    'carla_traffic_light_test_controller', 'experiment.launch.py',
    'run_controller_comparison.py', 'comparison_observer.py'}
STAGED_PROGRAMS = {'main_full_mission.py', 'run_full_mission_main.sh',
                   'run_full_mission_parking.sh', 'run_full_mission_signal.sh'}
HUD_PROGRAMS = {'demo_hud', 'runtime_demo_hud.py'}


def wrap(angle):
    """Wrap an angle to [-pi, pi]."""
    return math.atan2(math.sin(angle), math.cos(angle))


def finite(value):
    """Return True only for a finite real number (bool excluded)."""
    return isinstance(value, (int, float)) and not isinstance(value, bool) and math.isfinite(value)


def jsonable(value):
    """Strict JSON: non-finite numbers become null instead of NaN/Infinity."""
    if isinstance(value, dict):
        return {str(k): jsonable(v) for k, v in value.items()}
    if isinstance(value, (list, tuple)):
        return [jsonable(v) for v in value]
    if isinstance(value, float) and not math.isfinite(value):
        return None
    if value is None or isinstance(value, (bool, int, float, str)):
        return value
    return str(value)


# --------------------------------------------------------------------------
# Collection (read-only)
# --------------------------------------------------------------------------

def collect_identity():
    """Hash every scope with the native identity; record errors instead of raising."""
    from nmpc_source_identity import source_identity
    values, errors = {}, {}
    for scope in SCOPES:
        try:
            values[scope] = source_identity(ROOT, scope)
        except (RuntimeError, OSError, ValueError) as error:
            errors[scope] = str(error)
    return values, errors


def collect_proofs(identity):
    """Reuse the native admission lookups; each reads evidence files only."""
    import hashlib
    proofs = {}
    try:
        from run_context_adaptive_nmpc import latest_proof
        path = latest_proof('active_full')
        proofs['parking_active_full'] = {'path': str(path) if path else None}
    except Exception as error:  # noqa: BLE001 - recorded as a failed prerequisite
        proofs['parking_active_full'] = {'path': None, 'error': f'{type(error).__name__}: {error}'}
    try:
        from run_nmpc_active import road_predecessor
        # Same calibration digest run_nmpc_active.main binds to road stages.
        calibration = hashlib.sha256((ROOT / 'configs/nmpc_actuator.yaml').read_bytes()
                                     + (ROOT / 'configs/nmpc_steering_map.csv').read_bytes()
                                     ).hexdigest()
        path = road_predecessor(ROOT, 'E', calibration, identity['road']) \
            if identity.get('road') else None
        proofs['road_stage_E'] = {'path': str(path) if path else None,
                                  'actuator_config_sha256': calibration}
    except Exception as error:  # noqa: BLE001
        proofs['road_stage_E'] = {'path': None, 'error': f'{type(error).__name__}: {error}'}
    try:
        from run_nmpc_active import adaptive_admission
        if not identity.get('full'):
            raise RuntimeError('full identity unavailable')
        proofs['full_adaptive_shadow'] = {'path': str(adaptive_admission(identity['full']))}
    except Exception as error:  # noqa: BLE001
        proofs['full_adaptive_shadow'] = {'path': None,
                                          'error': f'{type(error).__name__}: {error}'}
    return proofs


def native_reference_gates():
    """Confirm the native post-route gates exist in the current source."""
    import inspect
    found = {}
    try:
        from project_support.baseline_manager import BaselineManager
        found['pre_engage_trajectory_ready'] = (
            callable(getattr(BaselineManager, 'trajectory_ready', None))
            and 'self.trajectory_ready()' in inspect.getsource(BaselineManager.step))
    except Exception as error:  # noqa: BLE001
        found['pre_engage_trajectory_ready'] = False
        found['pre_engage_error'] = f'{type(error).__name__}: {error}'
    try:
        import main_mission_diagnostics as diagnostics
        found['main_stale_watchdog'] = diagnostics.stale_reasons(
            {'point_count': 1, 'receipt_age_s': 2.01, 'header_age_s': 0.}) == ['receipt_age_s']
    except Exception as error:  # noqa: BLE001
        found['main_stale_watchdog'] = False
        found['main_stale_error'] = f'{type(error).__name__}: {error}'
    return found


def classify_process(cmdline, ancestors, pid):
    """Return a category for one command line using program basenames only."""
    if not cmdline or pid in ancestors:
        return None
    names = [Path(token).name for token in cmdline[:6]]
    if names[0] == 'CarlaUE4-Linux-Shipping':
        return 'carla_server'
    if names[0] in ('bash', 'sh') and len(cmdline) > 1 and cmdline[1] == '-c':
        return None   # an inline shell: classify its children, never its text
    for index, name in enumerate(names):
        if name in HUD_PROGRAMS:
            return 'hud'
        if name in MISSION_PROGRAMS:
            return 'mission'
        if name in STAGED_PROGRAMS:
            stage = names[index + 1] if index + 1 < len(names) else ''
            if stage == '--validate-args' or '--validate-args' in cmdline:
                return None
            return 'stack' if stage == 'stack' else 'mission'
    return None


def collect_processes():
    """Inventory CARLA, HUD, stack and mission processes plus the port 2000 owner."""
    import psutil
    me = psutil.Process()
    ancestors = {me.pid, *(p.pid for p in me.parents())}
    rows = {'carla_server': [], 'hud': [], 'mission': [], 'stack': []}
    for process in psutil.process_iter(['pid', 'ppid', 'exe', 'cmdline', 'create_time']):
        try:
            info = process.info
            kind = classify_process(info['cmdline'] or [], ancestors, info['pid'])
            if kind:
                rows[kind].append({'pid': info['pid'], 'ppid': info['ppid'], 'exe': info['exe'],
                                   'cmdline': (info['cmdline'] or [])[:8],
                                   'create_time': info['create_time']})
        except (psutil.NoSuchProcess, psutil.AccessDenied):
            continue
    try:
        listeners = sorted({c.pid for c in psutil.net_connections('tcp')
                            if c.laddr and c.laddr.port == 2000 and c.status == 'LISTEN'},
                           key=lambda v: (v is None, v))
        listener_error = None
    except (psutil.AccessDenied, OSError) as error:
        listeners, listener_error = [], str(error)
    return {'carla_server': rows['carla_server'], 'hud_processes': rows['hud'],
            'mission_processes': rows['mission'], 'stack_processes': rows['stack'],
            'port_2000_listeners': listeners, 'listener_error': listener_error,
            'self_pid': me.pid}


def make_observer():
    """Import ROS lazily so evaluation and tests run without a sourced workspace."""
    import rclpy
    from rclpy.node import Node
    from rclpy.parameter import Parameter
    from rclpy.qos import DurabilityPolicy, QoSProfile
    from autoware_adapi_v1_msgs.msg import RouteState
    from autoware_control_msgs.msg import Control
    from autoware_perception_msgs.msg import TrafficLightGroupArray
    from autoware_planning_msgs.msg import LaneletRoute, Trajectory
    from autoware_vehicle_msgs.msg import Engage, GearReport
    from nav_msgs.msg import Odometry
    from rosgraph_msgs.msg import Clock
    from std_msgs.msg import String

    def seconds(stamp):
        return stamp.sec + stamp.nanosec * 1e-9

    class Observer(Node):
        """Subscriptions and graph queries only (no publisher, client or service)."""

        def __init__(self):
            super().__init__(SELF_NODE, enable_rosout=False, start_parameter_services=False,
                             parameter_overrides=[Parameter('use_sim_time', value=True)])
            self.streams = {key: {'count': 0, 'receipt': None, 'value': None, 'values': []}
                            for key in TOPICS}
            self.trajectory = self.odometry = self.route = None
            live = QoSProfile(depth=10)
            latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
            subscriptions = {
                'clock': (Clock, live, lambda m: {'clock': seconds(m.clock)}),
                'state': (Odometry, live, self.keep_odometry),
                'applied': (Control, live, lambda m: {
                    'stamp': seconds(m.stamp), 'acceleration': m.longitudinal.acceleration,
                    'steering': m.lateral.steering_tire_angle}),
                'gear': (GearReport, live, lambda m: {'stamp': seconds(m.stamp),
                                                      'report': int(m.report)}),
                'engage': (Engage, latched, lambda m: {'stamp': seconds(m.stamp),
                                                       'engage': bool(m.engage)}),
                'route_state': (RouteState, latched, lambda m: {'stamp': seconds(m.stamp),
                                                                'state': int(m.state)}),
                'trajectory': (Trajectory, QoSProfile(depth=1), self.keep_trajectory),
                'signals': (TrafficLightGroupArray, live, lambda m: {
                    'stamp': seconds(m.stamp), 'groups': len(m.traffic_light_groups)}),
                'bridge': (String, latched, lambda m: json.loads(m.data)),
                'road_owner': (String, latched, lambda m: json.loads(m.data)),
                'parking': (String, latched, lambda m: {'data': m.data}),
                'route': (LaneletRoute, latched, self.keep_route),
            }
            for key, (kind, qos, parse) in subscriptions.items():
                self.create_subscription(kind, TOPICS[key],
                                         lambda m, k=key, p=parse: self.receive(k, p, m), qos)

        def keep_trajectory(self, message):
            self.trajectory = message
            return {'stamp': seconds(message.header.stamp), 'points': len(message.points)}

        def keep_odometry(self, m):
            self.odometry = m
            return {'stamp': seconds(m.header.stamp), 'x': m.pose.pose.position.x,
                    'y': m.pose.pose.position.y, 'speed': m.twist.twist.linear.x,
                    'yaw': 2 * math.atan2(m.pose.pose.orientation.z, m.pose.pose.orientation.w)}

        def keep_route(self, m):
            self.route = m
            return {'stamp': seconds(m.header.stamp), 'uuid': bytes(m.uuid.uuid).hex(),
                    'goal': {'x': m.goal_pose.position.x, 'y': m.goal_pose.position.y}}

        def receive(self, key, parse, message):
            stream = self.streams[key]
            try:
                value = parse(message)
            except (ValueError, TypeError) as error:
                value = {'parse_error': str(error)}
            stream['count'] += 1
            stream['receipt'] = time.monotonic()
            stream['value'] = value
            if key == 'clock' and len(stream['values']) < 2000:
                stream['values'].append(value['clock'])

        def ros_now(self):
            return self.get_clock().now().nanoseconds * 1e-9

        def graph(self, topics, hud_names):
            def full(namespace, name):
                return namespace.rstrip('/') + '/' + name
            nodes = [full(ns, n) for n, ns in self.get_node_names_and_namespaces()]
            publishers = {topic: [full(p.node_namespace, p.node_name)
                                  for p in self.get_publishers_info_by_topic(topic)]
                          for topic in topics}
            services = sorted({name for name, _ in self.get_service_names_and_types()})
            by_node = {}
            for node in sorted(set(hud_names + ['/' + SELF_NODE])):
                namespace, _, name = node.rpartition('/')
                try:
                    by_node[node] = sorted(topic for topic, _ in
                                           self.get_publisher_names_and_types_by_node(
                                               name, namespace or '/'))
                except Exception as error:  # noqa: BLE001 - node vanished between queries
                    by_node[node] = {'error': str(error)}
            return {'nodes': nodes, 'publishers': publishers, 'services': services,
                    'publications_by_node': by_node}

    return rclpy, Observer


def carla_actor_rows(world):
    """List every actor's id, type, role and parent from one get_actors call."""
    rows = []
    for actor in world.get_actors():
        try:
            rows.append({'id': actor.id, 'type': actor.type_id,
                         'role': actor.attributes.get('role_name', ''),
                         'parent': actor.parent.id if actor.parent else None})
        except RuntimeError:
            continue
    return rows


def ego_state(actor, snapshot=None):
    """Physical ego state from the client cache (ROS map axes, body yaw)."""
    source = snapshot.find(actor.id) if snapshot is not None else actor
    if source is None:
        return None   # ego left the world during the window
    transform = source.get_transform()
    velocity = source.get_velocity()
    angular = source.get_angular_velocity()
    control = actor.get_control()
    return {'x': transform.location.x, 'y': -transform.location.y,
            'z': transform.location.z, 'yaw': -math.radians(transform.rotation.yaw),
            'speed_mps': velocity.length(), 'angular_velocity': angular.length(),
            'control': {'reverse': bool(control.reverse), 'gear': int(control.gear),
                        'manual_gear_shift': bool(control.manual_gear_shift),
                        'hand_brake': bool(control.hand_brake),
                        'throttle': control.throttle, 'brake': control.brake}}


def preview_measurement(node, goal_pose):
    """Apply the native pre-engage predicate to the live preview route (no side effects)."""
    from types import SimpleNamespace
    from project_support.baseline_manager import BaselineManager
    trajectory, route, odometry = node.trajectory, node.route, node.odometry
    state = node.streams['route_state']['value'] or {}
    accepted = state.get('stamp') if state.get('state') == ROUTE_SET else None
    details = {'route_set_stamp': accepted}
    if route is not None:
        goal = route.goal_pose.position
        details.update(route_uuid=bytes(route.uuid.uuid).hex(),
                       goal_error_m=math.hypot(goal.x - goal_pose['x'], goal.y - goal_pose['y']))
    if trajectory is not None and trajectory.points and odometry is not None:
        p = odometry.pose.pose.position
        stamp = trajectory.header.stamp.sec + trajectory.header.stamp.nanosec * 1e-9
        details.update(
            nearest_m=min(math.hypot(t.pose.position.x - p.x, t.pose.position.y - p.y)
                          for t in trajectory.points),
            max_velocity_mps=max(t.longitudinal_velocity_mps for t in trajectory.points),
            header_after_route_s=stamp - accepted if accepted is not None else None)
    native = False
    if odometry is not None and accepted is not None:
        # The manager's own predicate on a stand-in: route acceptance is the
        # SET stamp, no previous route, completion target already frozen.
        gate = SimpleNamespace(route=route, trajectory=trajectory, odom=odometry,
                               old_route_uuid=None, goal=goal_pose, route_accepted_ros=accepted,
                               completion_target={'source': 'readiness_probe'},
                               accepted_route_uuid=None)
        native = bool(BaselineManager.trajectory_ready(gate))
    details['native_pre_engage_gate'] = native
    return details


def observe(timeout, mode, phase, goal_pose):
    """One CARLA client, one ROS node, fixed window; returns raw observations."""
    obs = {'carla': {}, 'ros': {}, 'carla_rpc': []}
    rclpy, Observer = make_observer()
    rclpy.init()
    node = None
    try:
        node = Observer()
        start = time.monotonic()
        import carla
        from main_full_mission import inventory
        from project_support.parking_scene import snapshot_ready
        world = egos = None
        try:
            obs['carla_rpc'] += ['get_world', 'get_server_version', 'get_map', 'get_settings',
                                 'get_actors', 'get_actor(ego)']
            client = carla.Client('127.0.0.1', 2000)
            client.set_timeout(CARLA_RPC_TIMEOUT_S)
            world = client.get_world()
            snapshot_ready(world)   # waits for the owner's tick; never ticks
            settings = world.get_settings()
            first = world.get_snapshot()
            actors = carla_actor_rows(world)
            vehicles = inventory(world)
            egos = [a for a in (world.get_actor(r['id']) for r in vehicles
                                if r['role'] == 'ego_vehicle') if a is not None]
            obs['carla'] = {
                'server_version': client.get_server_version(), 'world_id': world.id,
                'map': world.get_map().name.rsplit('/', 1)[-1],
                'synchronous_mode': settings.synchronous_mode,
                'fixed_delta_seconds': settings.fixed_delta_seconds,
                'frame_start': first.frame, 'elapsed_start': first.timestamp.elapsed_seconds,
                'actors': actors, 'vehicles': vehicles,
                'ego_start': ego_state(egos[0]) if len(egos) == 1 else None}
        except RuntimeError as error:
            obs['carla']['error'] = f'{type(error).__name__}: {error}'
            world = egos = None
        # The window starts after the CARLA baseline frame, so frame/clock
        # advance is always judged over at least OBSERVE_S of wall time.
        window = time.monotonic()
        deadline = max(start + timeout, window + OBSERVE_S)
        ros_start = node.ros_now()
        need = ['clock', 'state', 'gear', 'engage', 'route_state', 'signals', 'bridge']
        repeated = ['clock', 'state'] + (['trajectory', 'applied'] if phase == 'ready' else [])
        if mode != 'stock':
            need.append('road_owner')
        if phase == 'ready':
            need.append('route')
        while time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=.02)
            # Waiting only for samples to arrive; the criteria never change.
            if (time.monotonic() - window >= OBSERVE_S
                    and all(node.streams[k]['count'] >= 2 for k in repeated)
                    and all(node.streams[k]['count'] for k in need)):
                break
        end_wall = time.monotonic()
        ros_end = node.ros_now()
        if world is not None and not obs['carla'].get('error'):
            try:
                last = world.get_snapshot()
                obs['carla'].update(frame_end=last.frame,
                                    elapsed_end=last.timestamp.elapsed_seconds)
                if len(egos) == 1:
                    obs['carla']['ego_end'] = ego_state(egos[0], last)
            except RuntimeError as error:
                obs['carla']['error_end'] = f'{type(error).__name__}: {error}'
        streams = {}
        for key, stream in node.streams.items():
            receipt = stream['receipt']
            streams[key] = {'count': stream['count'], 'value': stream['value'],
                            'receipt_age_s': end_wall - receipt if receipt else None}
        streams['clock']['values'] = node.streams['clock']['values']
        from main_mission_diagnostics import trajectory_snapshot
        trajectory = trajectory_snapshot(node.trajectory, node.streams['trajectory']['receipt'],
                                         ros_end, end_wall)
        hud_names = [ns.rstrip('/') + '/' + name
                     for name, ns in node.get_node_names_and_namespaces() if name == 'demo_hud']
        topics = sorted(set(COMMON_OWNERS) | set(MODE_OWNERS['nmpc_ready'])
                        | set(MODE_OWNERS['stock']) | set(SINGLE_WRITER) | set(MISSION_TOPICS)
                        | set(_trajectory_topics().values())
                        | {TOPICS['road_owner'], TOPICS['bridge']})
        obs['ros'] = {'window_s': end_wall - window, 'ros_start': ros_start, 'ros_end': ros_end,
                      'streams': streams, 'trajectory': trajectory,
                      'graph': node.graph(topics, hud_names)}
        if phase == 'ready':
            obs['ros']['preview'] = preview_measurement(node, goal_pose)
    finally:
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    return obs


def _trajectory_topics():
    from main_mission_diagnostics import TRAJECTORY_TOPICS
    return TRAJECTORY_TOPICS


# --------------------------------------------------------------------------
# Evaluation (pure; unit-tested with synthetic observations)
# --------------------------------------------------------------------------

def evaluate(obs, mode, start_pose, vehicle_model, trajectory_topics, stale_reasons,
             requested='pre-route'):
    """Return named checks and the observed planning/reference phase."""
    checks = {}
    nmpc_ready = mode != 'stock'

    def put(name, reasons, **detail):
        checks[name] = {'ok': not reasons, 'reasons': reasons, **detail}

    if obs.get('collection_error'):
        put('collection', [obs['collection_error']])

    # Source identity and native prerequisite proofs.
    identity = obs.get('identity', {})
    reasons = [f'{s}: {e}' for s, e in identity.get('errors', {}).items()]
    reasons += [f'{s} identity unavailable' for s in SCOPES
                if not identity.get('start', {}).get(s) and s not in identity.get('errors', {})]
    if identity.get('start') != identity.get('end'):
        reasons.append('source identity changed during the readiness check')
    put('source_identity', reasons, values=identity.get('start'))
    required = {'adaptive': ('parking_active_full', 'road_stage_E', 'full_adaptive_shadow'),
                'fixed': ('parking_active_full', 'road_stage_E'), 'stock': ()}[mode]
    proofs = obs.get('proofs', {})
    put('prerequisite_proofs',
        [f'{key}: ' + (proofs.get(key, {}).get('error') or 'no current-source live PASS')
         for key in required if not proofs.get(key, {}).get('path')],
        required=list(required), proofs=proofs)

    processes = obs.get('processes', {})
    servers = processes.get('carla_server', [])
    reasons = []
    if processes.get('error'):
        reasons.append(processes['error'])
    if len(servers) != 1:
        reasons.append(f'expected one CARLA server process, found {len(servers)}')
    elif servers[0].get('exe') != str(EXPECTED_SERVER):
        reasons.append(f'unexpected CARLA executable {servers[0].get("exe")}')
    if len(servers) == 1 and processes.get('port_2000_listeners') != [servers[0]['pid']]:
        reasons.append('port 2000 listener is not the single CARLA server: '
                       + str(processes.get('port_2000_listeners'))
                       + (f' ({processes["listener_error"]})'
                          if processes.get('listener_error') else ''))
    if processes.get('mission_processes'):
        reasons.append('mission/controller process already running: ' + ', '.join(
            f'{p["pid"]}:{" ".join(p["cmdline"][:3])}' for p in processes['mission_processes']))
    if len(processes.get('hud_processes', [])) > 1:
        reasons.append('more than one HUD process')
    put('processes', reasons)

    carla = obs.get('carla', {})
    reasons = [carla[k] for k in ('error', 'error_end') if carla.get(k)]
    if not carla.get('error'):
        if carla.get('map') != 'Town05':
            reasons.append(f'map is {carla.get("map")}, Main mission requires Town05')
        if carla.get('synchronous_mode') is not True or not finite(
                carla.get('fixed_delta_seconds')) or abs(
                    carla['fixed_delta_seconds'] - CARLA_STEP_S) > 1e-9:
            reasons.append('interface must own synchronous physics dt 0.05')
        if not (finite(carla.get('frame_end'))
                and carla['frame_end'] > carla.get('frame_start', 0)):
            reasons.append('CARLA frame did not advance during the window')
        if not (finite(carla.get('elapsed_end'))
                and carla['elapsed_end'] > carla.get('elapsed_start', math.inf)):
            reasons.append('CARLA elapsed time did not advance during the window')
    put('carla_world', reasons, map=carla.get('map'), world_id=carla.get('world_id'),
        frames=[carla.get('frame_start'), carla.get('frame_end')])

    # Ego: identity, stationarity, start pose and actual gear.
    vehicles = carla.get('vehicles', [])
    egos = [v for v in vehicles if v.get('role') == 'ego_vehicle']
    reasons = []
    if len(egos) != 1:
        reasons.append(f'expected exactly one ego_vehicle, found {len(egos)}')
    elif egos[0].get('model') != vehicle_model:
        reasons.append(f'ego model {egos[0].get("model")} != {vehicle_model}')
    others = [f'{v.get("id")}:{v.get("model")}:{v.get("role")}' for v in vehicles
              if v.get('role') != 'ego_vehicle']
    if others:
        reasons.append('Main mission forbids NPC/unowned vehicles: ' + ', '.join(others))
    states = [s for s in (carla.get('ego_start'), carla.get('ego_end')) if s]
    if len(egos) == 1 and len(states) != 2:
        reasons.append('ego state unavailable at window start/end')
    for label, state in zip(('start', 'end'), states):
        if not state['speed_mps'] < STOPPED_MPS:
            reasons.append(f'ego moving at window {label}: {state["speed_mps"]:.4f} m/s')
        if not state['angular_velocity'] <= SETTLED_ANGULAR:
            reasons.append(f'ego rotating at window {label}: {state["angular_velocity"]:.4f}')
    pose = {}
    if states:
        last = states[-1]
        pose = {'position_error_m': math.hypot(last['x'] - start_pose['x'],
                                               last['y'] - start_pose['y']),
                'yaw_error_rad': abs(wrap(last['yaw'] - start_pose['yaw']))}
        if not pose['position_error_m'] <= START_POSITION_M:
            reasons.append(f'ego {pose["position_error_m"]:.3f} m from scenario start')
        if not pose['yaw_error_rad'] <= START_YAW_RAD:
            reasons.append(f'ego yaw {pose["yaw_error_rad"]:.4f} rad from scenario start')
    put('ego', reasons, start_pose_error=pose, states=states)

    streams = obs.get('ros', {}).get('streams', {})
    reasons = []
    for label, state in zip(('start', 'end'), states):
        control = state['control']
        if control['reverse'] or control['gear'] < 0:
            reasons.append(f'CARLA control is reverse at window {label}: {control}')
        if control['manual_gear_shift']:
            reasons.append(f'CARLA manual gear (parking ownership) active at {label}')
    gear = streams.get('gear', {})
    if (gear.get('value') or {}).get('report') != GEAR_DRIVE:
        reasons.append(f'measured gear report is not DRIVE: {gear.get("value")}')
    if not (finite(gear.get('receipt_age_s')) and gear['receipt_age_s'] < FRESH_S):
        reasons.append(f'gear report stale or missing: age={gear.get("receipt_age_s")}')
    put('gear', reasons, ros=gear.get('value'))

    graph = obs.get('ros', {}).get('graph', {})
    nodes = graph.get('nodes', [])
    publishers = graph.get('publishers', {})
    services = set(graph.get('services', []))
    hud_nodes = [n for n in nodes if n.rsplit('/', 1)[-1] == 'demo_hud']
    hud_sensors = [a for a in carla.get('actors', []) if a.get('role') in HUD_SENSORS]
    ego_id = egos[0]['id'] if len(egos) == 1 else None

    # Clock and odometry freshness (simulation must be advancing now).
    clock = streams.get('clock', {})
    values = clock.get('values', [])
    ros = obs.get('ros', {})
    reasons = []
    if len(values) < 2:
        reasons.append(f'fewer than two /clock samples ({len(values)})')
    elif any(b <= a for a, b in zip(values, values[1:])):
        reasons.append('/clock did not strictly advance')
    if not (finite(clock.get('receipt_age_s')) and clock['receipt_age_s'] < FRESH_S):
        reasons.append(f'/clock stale: age={clock.get("receipt_age_s")}')
    if not (finite(ros.get('ros_end')) and finite(ros.get('ros_start'))
            and ros['ros_end'] > ros['ros_start']):
        reasons.append('node simulation clock did not advance')
    put('clock', reasons, samples=len(values),
        advanced_s=(values[-1] - values[0]) if len(values) >= 2 else None)
    state = streams.get('state', {})
    value = state.get('value') or {}
    header_age = (ros['ros_end'] - value['stamp']
                  if finite(ros.get('ros_end')) and finite(value.get('stamp')) else None)
    reasons = []
    if state.get('count', 0) < 2:
        reasons.append('fewer than two odometry samples')
    if not (finite(state.get('receipt_age_s')) and state['receipt_age_s'] < FRESH_S):
        reasons.append(f'odometry receipt stale: age={state.get("receipt_age_s")}')
    if not (header_age is not None and 0. <= header_age < FRESH_S):
        reasons.append(f'odometry header age outside [0, {FRESH_S}): {header_age}')
    if not (finite(value.get('speed')) and abs(value['speed']) < STOPPED_MPS):
        reasons.append(f'odometry speed not stopped: {value.get("speed")}')
    put('odometry', reasons, header_age_s=header_age, receipt_age_s=state.get('receipt_age_s'))

    engage = streams.get('engage', {})
    reasons = []
    if (engage.get('value') or {}).get('engage') is not False:
        reasons.append(f'vehicle gate is not disengaged: {engage.get("value")}')
    if not (finite(engage.get('receipt_age_s')) and engage['receipt_age_s'] < FRESH_S):
        reasons.append(f'engage status stale: age={engage.get("receipt_age_s")}')
    put('disengaged', reasons)

    if requested == 'ready':
        applied = streams.get('applied', {})
        value = applied.get('value') or {}
        age = applied.get('receipt_age_s')
        reasons = []
        if applied.get('count', 0) < 2 or not (finite(age) and 0 <= age <= .3):
            reasons.append(f'disengaged gate output missing or stale: receipt age={age}')
        if not all(finite(value.get(k)) for k in ('acceleration', 'steering')):
            reasons.append('gate output has missing or nonfinite longitudinal/lateral command')
        put('stationary_gate_output', reasons, **applied)

    # Publisher ownership, including mission-owned writers that must be absent.
    expected = dict(COMMON_OWNERS, **MODE_OWNERS['nmpc_ready' if nmpc_ready else 'stock'])
    reasons = [f'{topic}: publishers {publishers.get(topic)} != {owners}'
               for topic, owners in expected.items() if publishers.get(topic) != owners]
    reasons += [f'{topic}: {len(publishers.get(topic, []))} publishers, expected 1'
                for topic in SINGLE_WRITER if len(publishers.get(topic, [])) != 1]
    reasons += [f'{topic}: mission-owned writer present before start {publishers[topic]}'
                for topic in MISSION_TOPICS if publishers.get(topic)]
    reasons += [f'mission node present before start: {n}' for n in MISSION_NODES if n in nodes]
    reasons += [f'{n}: {nodes.count(n)} instances, expected 1' for n in CORE_NODES
                if nodes.count(n) != 1]
    gate_count = nodes.count('/nmpc_road_gate')
    if gate_count != (1 if nmpc_ready else 0):
        reasons.append(f'/nmpc_road_gate instances {gate_count} do not match mode {mode}')
    put('control_ownership', reasons,
        publishers={t: publishers.get(t) for t in sorted(set(expected) | set(MISSION_TOPICS))})

    if nmpc_ready:
        owner = streams.get('road_owner', {})
        status = owner.get('value') or {}
        reasons = []
        if not (finite(owner.get('receipt_age_s')) and owner['receipt_age_s'] < FRESH_S):
            reasons.append(f'road owner status stale: age={owner.get("receipt_age_s")}')
        for key, want in (('owner', 'Stock'), ('engaged', False), ('failed', None),
                          ('phase', 'WAIT_START'), ('owner_epoch', 0)):
            if status.get(key, '<missing>') != want:
                reasons.append(f'road owner {key}={status.get(key, "<missing>")!r}, '
                               f'fresh stack requires {want!r}')
        if (status.get('forwarded') or {}).get('NMPC', 0) != 0:
            reasons.append('road owner already forwarded NMPC commands')
        put('road_owner', reasons, status=status)

    # Planning stack (components, topics, services) and the reference phase.
    trajectory_publishers = {key: publishers.get(topic, [])
                             for key, topic in trajectory_topics.items()}
    reasons = [f'{n}: {nodes.count(n)} instances, expected 1' for n in PLANNING_NODES
               if nodes.count(n) != 1]
    reasons += [f'{key} trajectory topic: {len(owners)} publishers, expected 1'
                for key, owners in trajectory_publishers.items() if len(owners) != 1]
    wanted = COMMON_SERVICES + (NMPC_SERVICES if nmpc_ready else ())
    reasons += [f'service unavailable: {s}' for s in wanted if s not in services]
    bridge = (streams.get('bridge', {}).get('value') or {})
    if bridge.get('ready') is not True:
        reasons.append(f'traffic signal bridge not ready: {bridge.get("reason")}')
    signals = streams.get('signals', {})
    if not (finite(signals.get('receipt_age_s')) and signals['receipt_age_s'] < FRESH_S):
        reasons.append(f'traffic signal stream stale: age={signals.get("receipt_age_s")}')
    put('planning_stack', reasons, trajectory_publishers=trajectory_publishers)

    route = (streams.get('route_state', {}).get('value') or {}).get('state')
    count = streams.get('trajectory', {}).get('count', 0)
    snapshot = ros.get('trajectory') or {}
    gates = obs.get('native_reference_gates', {})
    reference = {'phase_requested': requested, 'route_state': ROUTE_NAMES.get(route, route),
                 'trajectory_messages': count, 'trajectory': snapshot, 'native_gates': gates,
                 'measured_now': False}
    reasons = []

    def measure():
        stale = stale_reasons(snapshot) if snapshot else ['missing_trajectory']
        reference.update(measured_now=True, stale_reasons=stale)
        return stale

    if route is None:
        # The AD API withholds RouteState until the planner has map and odometry.
        phase = 'UNKNOWN'
        reasons.append('route API not ready: no /api/routing/state (planner initializing?)')
    elif requested == 'pre-route' and route == ROUTE_UNSET and count == 0:
        phase = 'PRE_ROUTE'
        reference['status'] = 'NOT_PUBLISHED_BEFORE_ROUTE'
        reference['enforced_after_route_by'] = [
            'BaselineManager.trajectory_ready before engage (new route UUID, header >= '
            'route acceptance + 0.3 s, nearest point <= 3 m, positive velocity)',
            'MainTelemetry 2 s receipt/header stale watchdog while moving']
        if not (gates.get('pre_engage_trajectory_ready') and gates.get('main_stale_watchdog')):
            reasons.append('native post-route reference gates not found in current source')
    elif route == ROUTE_UNSET and count:
        phase = 'INCONSISTENT'
        reasons.append(f'{count} trajectory messages while route is UNSET')
    elif requested == 'pre-route':
        phase = 'ROUTE_PRESENT'
        stale = measure()
        reference['status'] = 'FRESH' if not stale else 'STALE'
        reasons.append(f'route already {ROUTE_NAMES.get(route, route)} in the pre-route phase')
    elif route != ROUTE_SET:
        phase = 'NO_PREVIEW_ROUTE'
        reasons.append(f'ready phase needs the stationary preview route SET, found '
                       f'{ROUTE_NAMES.get(route, route)}')
    else:
        phase = 'STATIONARY_ROUTE_PREVIEW'
        stale = measure()
        preview = ros.get('preview') or {}
        reference['preview'] = preview
        if count < 2:
            reasons.append(f'trajectory not republished during the window ({count} messages)')
        if stale:
            reasons.append(f'actual reference stale (native 2 s rule): {stale}')
        if preview.get('native_pre_engage_gate') is not True:
            reasons.append('native BaselineManager.trajectory_ready rejects the current '
                           'reference: ' + json.dumps(jsonable(preview), sort_keys=True))
        receipt = obs.get('preview_receipt')
        if receipt is not None and (receipt.get('error')
                                    or receipt.get('uuid') != preview.get('route_uuid')):
            reasons.append('route is not this session preview: '
                           + (receipt.get('error') or f'{preview.get("route_uuid")} != '
                              f'{receipt.get("uuid")}'))
        reference['status'] = 'FRESH' if not reasons else 'NOT_FRESH'
        reference['after_start'] = ('the native mission clears this preview, requests its own '
                                    'route and re-applies trajectory_ready before engage')
    reference['phase'] = phase
    put('reference_phase', reasons, **reference)

    # HUD: display-only, separately owned sensors, no ROS writers.
    publications = graph.get('publications_by_node', {})
    reasons = []
    if len(hud_nodes) > 1:
        reasons.append(f'{len(hud_nodes)} HUD nodes')
    for name in hud_nodes:
        topics = publications.get(name)
        if not isinstance(topics, list):
            reasons.append(f'{name}: publications unavailable {topics}')
        elif set(topics) - set(HUD_ALLOWED_PUBLICATIONS):
            extra = sorted(set(topics) - set(HUD_ALLOWED_PUBLICATIONS))
            reasons.append(f'{name} publishes {extra}')
    for role in HUD_SENSORS:
        owned = [a for a in hud_sensors if a['role'] == role]
        if len(owned) > 1:
            reasons.append(f'{len(owned)} {role} sensors')
        if any(a['type'] != HUD_SENSORS[role] or a['parent'] != ego_id for a in owned):
            reasons.append(f'{role} not a {HUD_SENSORS[role]} attached to the ego')
    if hud_sensors and not hud_nodes and not processes.get('hud_processes'):
        reasons.append('orphan HUD sensors without a HUD process/node: '
                       + str([a['id'] for a in hud_sensors]))
    put('hud_separation', reasons, hud_nodes=hud_nodes,
        hud_processes=[p['pid'] for p in processes.get('hud_processes', [])],
        hud_sensor_ids=[a['id'] for a in hud_sensors],
        camera_attached=any(a['role'] == 'demo_hud_rgb' for a in hud_sensors))

    # Remaining actors: map traffic actors, the ego, interface sensors, HUD sensors.
    reasons = []
    interface = {}
    for actor in carla.get('actors', []):
        kind = actor.get('type', '')
        if kind.startswith(('traffic.', 'vehicle.')) or kind == 'spectator' \
                or actor.get('role') in HUD_SENSORS:
            continue
        if kind in INTERFACE_SENSORS and actor.get('parent') == ego_id and ego_id is not None:
            interface[kind] = interface.get(kind, 0) + 1
            continue
        reasons.append(f'unexpected actor {actor.get("id")}:{kind}:{actor.get("role")}'
                       f' parent={actor.get("parent")}')
    reasons += [f'{n} ego {kind} sensors (duplicate interface?)'
                for kind, n in interface.items() if n > 1]
    put('actors', reasons, interface_sensors=interface)

    own = publications.get('/' + SELF_NODE)
    put('self_read_only',
        [] if isinstance(own, list) and set(own) <= {'/parameter_events'}
        else [f'readiness node publications {own}'],
        publications=own, carla_rpc=obs.get('carla_rpc', []))

    return checks, phase


def verdict(checks, phase):
    """Overall status and an explicit, phase-limited meaning; never a bare READY."""
    failures = [{'check': name, 'reason': reason}
                for name, check in checks.items() for reason in check['reasons']]
    status = 'PASS' if not failures else 'FAIL'
    if status == 'FAIL':
        meaning = 'NOT_READY: do not start the mission; see failures.'
    elif phase == 'STATIONARY_ROUTE_PREVIEW':
        meaning = ('STATIONARY_PREVIEW_PASS: disengaged stopped ego, fresh actual reference '
                   'on the preview route now; the mission re-requests its route and the '
                   'native pre-engage gate re-checks freshness.')
    else:
        meaning = ('PRE_ROUTE_PASS: stack, ego and ownership ready with no route; reference '
                   'freshness is not measured (none is published before a route) and is '
                   'enforced by the native pre-engage gate after the route.')
    return status, meaning, failures


def main(argv=None):
    """Collect, evaluate, write a new JSON report; exit 0 only for PASS."""
    parser = argparse.ArgumentParser(description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('--output', type=Path, required=True,
                        help='new JSON report path (never overwritten)')
    parser.add_argument('--timeout', type=float, default=15.,
                        help=f'maximum observation seconds (>= {OBSERVE_S})')
    parser.add_argument('--mode', choices=MODES, default='adaptive',
                        help='controller the next mission uses (selects proofs/topology)')
    parser.add_argument('--phase', choices=PHASES, default='pre-route',
                        help='pre-route: no route yet; ready: stationary preview route set')
    parser.add_argument('--preview-receipt', type=Path,
                        help='ready only: final_demo_route.py receipt whose UUID must match')
    args = parser.parse_args(argv)
    if not finite(args.timeout) or args.timeout < OBSERVE_S:
        parser.error(f'--timeout must be finite and >= {OBSERVE_S}')
    if args.preview_receipt and args.phase != 'ready':
        parser.error('--preview-receipt is only valid with --phase ready')
    output = args.output.expanduser().resolve()
    output.parent.mkdir(parents=True, exist_ok=True)
    try:
        stream = output.open('x')
    except FileExistsError:
        print(f'FINAL_DEMO_READINESS FAIL output exists, not overwritten: {output}',
              file=sys.stderr, flush=True)
        return 2
    started = datetime.now(timezone.utc)
    obs = {'environment': {key: os.environ.get(key) for key in (
        'ROS_DOMAIN_ID', 'ROS_LOCALHOST_ONLY', 'RMW_IMPLEMENTATION', 'CYCLONEDDS_URI',
        'NMPC_CONTEXT_RESULTS')}}
    obs['environment'].update(python=sys.executable, cwd=os.getcwd())
    if args.preview_receipt:
        try:
            obs['preview_receipt'] = {'path': str(args.preview_receipt), 'uuid': json.loads(
                args.preview_receipt.read_text())['uuid']}
        except (OSError, ValueError, KeyError, TypeError) as error:
            obs['preview_receipt'] = {'path': str(args.preview_receipt),
                                      'error': f'unreadable receipt: {error}'}
    start_pose = vehicle_model = None
    trajectory_topics, stale_reasons = {}, (lambda snapshot: ['unavailable'])
    try:
        from project_support.scenarios import load_scenario
        from main_mission_diagnostics import TRAJECTORY_TOPICS, stale_reasons
        trajectory_topics = TRAJECTORY_TOPICS
        scenario = load_scenario(SCENARIO_FILE, SCENARIO)
        start_pose, vehicle_model = scenario['start_pose'], scenario['vehicle']
        identity, errors = collect_identity()
        obs['identity'] = {'start': identity, 'errors': errors}
        obs['proofs'] = collect_proofs(identity)
        obs['native_reference_gates'] = native_reference_gates()
        obs['processes'] = collect_processes()
        obs.update(observe(args.timeout, args.mode, args.phase, scenario['goal_pose']))
        obs['identity']['end'], _ = collect_identity()
    except Exception as error:  # noqa: BLE001 - every failure is reported, fail closed
        obs['collection_error'] = f'{type(error).__name__}: {error}'
    if start_pose is None:
        start_pose, vehicle_model = {'x': math.nan, 'y': math.nan, 'yaw': math.nan}, None
    checks, phase = evaluate(obs, args.mode, start_pose, vehicle_model,
                             trajectory_topics, stale_reasons, args.phase)
    status, meaning, failures = verdict(checks, phase)
    report = {'schema': SCHEMA, 'status': status, 'scope': 'pre_start:' + args.phase,
              'verdict': meaning, 'mode': args.mode, 'phase_requested': args.phase,
              'planning_phase': phase,
              'reference_freshness': {k: checks['reference_phase'].get(k) for k in (
                  'phase', 'status', 'measured_now', 'stale_reasons',
                  'enforced_after_route_by', 'after_start')},
              'failures': failures, 'checks': checks,
              'started_utc': started.isoformat(),
              'finished_utc': datetime.now(timezone.utc).isoformat(),
              'thresholds': {'stopped_mps': STOPPED_MPS, 'fresh_s': FRESH_S,
                             'start_position_m': START_POSITION_M,
                             'start_yaw_rad': START_YAW_RAD, 'observe_s': OBSERVE_S,
                             'trajectory_stale_s': 2.0},
              'observations': obs}
    with stream:
        stream.write(json.dumps(jsonable(report), indent=2, allow_nan=False) + '\n')
    print(f'FINAL_DEMO_READINESS {status} scope=pre_start:{args.phase} mode={args.mode} '
          f'phase={phase} '
          f'reference={report["reference_freshness"].get("status")} failures={len(failures)} '
          f'output={output}', flush=True)
    for failure in failures:
        print(f'  - {failure["check"]}: {failure["reason"]}', flush=True)
    return 0 if status == 'PASS' else 2


if __name__ == '__main__':
    raise SystemExit(main())
