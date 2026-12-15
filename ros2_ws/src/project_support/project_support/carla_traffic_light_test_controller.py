"""Validation only. Own signals, observe existing Stock run; never route/engage."""
import csv
from datetime import datetime, timezone
import json
import math
from pathlib import Path
import signal
import time
from typing import NamedTuple

import yaml
import rclpy
from rclpy.node import Node
from rclpy.clock import Clock, ClockType
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.qos import QoSProfile, DurabilityPolicy
from rclpy.signals import SignalHandlerOptions
from autoware_perception_msgs.msg import TrafficLightGroupArray, TrafficLightElement
from autoware_planning_msgs.msg import LaneletRoute, Trajectory
from nav_msgs.msg import Odometry
from std_msgs.msg import String
from project_support.carla_traffic_light_bridge import TOPIC, discover
from project_support.traffic_signal_mapping import load_mapping, project, verify_mapping
from project_support.traffic_signal_validation import SignalOverride, Sequence
from project_support.parking_scene import snapshot_ready


def stamp_seconds(stamp):
    return stamp.sec + stamp.nanosec*1e-9


class OdomReceipt(NamedTuple):
    sequence: int
    header_ns: int
    callback_ros_ns: int
    callback_wall_ns: int
    callback_monotonic: float
    advanced_monotonic: float
    discontinuity_sequence: int


class TestController(Node):
    def __init__(self):
        super().__init__('carla_traffic_light_test_controller')
        self.override = None
        self.csv_file = None
        self.done = False
        self.report = dict(status='NOT_VERIFIED', reason='Validation initializing',
                           parking_approach_reached=False, restoration_errors=[])
        defaults = dict(mapping_file='', candidate_file='', scenarios_file='', output_dir='',
                        host='localhost', port=2000, role_name='ego_vehicle', timeout_s=300.)
        for key, value in defaults.items():
            self.declare_parameter(key, value)
        param = lambda name: self.get_parameter(name).value
        self.document = load_mapping(param('mapping_file'))
        verify_mapping(self.document, self.document['map_path'])
        candidate = yaml.safe_load(Path(param('candidate_file')).read_text())['candidate']
        self.path = candidate['reference_path']
        scenario = yaml.safe_load(Path(param('scenarios_file')).read_text())['scenarios']['full_mission_01_validation']
        self.goal = scenario['goal_pose']
        self.stop_s = {s['opendrive_id']: project(s['carla_stop_pose'], self.path)['s_m']
                       for s in self.document['signals']}
        self.reg_ids = {s['opendrive_id']: s['publish_id'] for s in self.document['signals']}
        self.folder = Path(param('output_dir')) / datetime.now(timezone.utc).strftime('%Y%m%dT%H%M%S_%fZ')
        self.folder.mkdir(parents=True, exist_ok=False)
        self.report.update(mapping=self.document, result_directory=str(self.folder),
                           timing_basis='ROS simulation seconds; watchdog uses monotonic wall time',
                           stop_distance_basis='frontmost CARLA bounding-box vertex projected onto candidate route')
        self.csv_file = (self.folder/'traffic_signal_validation.csv').open('w', newline='')
        self.writer = csv.DictWriter(self.csv_file, fieldnames=['t', 'phase', 'state_2413', 'state_2395',
            'publish_id_2413', 'publish_id_2395', 'base_s_m', 'remaining_m', 'speed_mps',
            'trajectory_stop', 'signal_fresh', 'route_uuid'])
        self.writer.writeheader()
        self.odom_file = (self.folder/'odometry_receipts.csv').open('x', newline='')
        self.odom_writer = csv.writer(self.odom_file)
        self.odom_writer.writerow(OdomReceipt._fields)
        self.timer_file = (self.folder/'signal_timer.csv').open('x', newline='')
        self.timer_writer = csv.writer(self.timer_file)
        self.timer_writer.writerow(('entry_monotonic', 'exit_monotonic', 'ros_entry_ns',
                                    'odom_sequence_at_entry', 'odom_sequence_at_exit'))
        self.arm_odom_sequence = None
        self.sequence = Sequence()
        self.odom = self.trajectory = self.route = self.signals = None
        self.bridge_ready = False
        self.received = {}
        self.route_uuid = None
        self.route_received_ros = None
        self.startup_state = None
        self.start_wall = time.monotonic()
        self.last_clock = None
        self.last_clock_wall = self.start_wall
        self.goal_since = None
        self.start_observed = False
        self.last_log = 0.
        self.signal_change_deadline = 0.
        self.stop_seen = self.clear_seen = self.crossed_main = self.crossed_second = False
        self.green_seen = self.red_seen = False
        # Keep route, planning and signal updates serialized with CARLA sampling.
        # Odometry and the node's /clock subscription can run on the other worker.
        self.sample_group = MutuallyExclusiveCallbackGroup()
        self.subscriptions_owned = [
            self.create_subscription(Odometry, '/localization/kinematic_state', self.receive_odom, 1),
            self.create_subscription(Trajectory, '/planning/trajectory', lambda m: self.receive('trajectory', m),
                                     1, callback_group=self.sample_group),
            self.create_subscription(TrafficLightGroupArray, TOPIC, lambda m: self.receive('signals', m),
                                     1, callback_group=self.sample_group),
            self.create_subscription(LaneletRoute, '/planning/mission_planning/route', lambda m: self.receive('route', m),
                QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL), callback_group=self.sample_group),
            self.create_subscription(String, '/traffic_signal_bridge/status', self.on_bridge,
                QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL), callback_group=self.sample_group)]
        self.client = self.world = self.targets = self.ego = None
        self.timer = self.create_timer(.05, self.tick, clock=Clock(clock_type=ClockType.STEADY_TIME),
                                      callback_group=self.sample_group)
        self.save()

    def on_bridge(self, msg):
        self.bridge_ready = json.loads(msg.data).get('ready', False)
        self.received['bridge'] = time.monotonic()

    def receive(self, name, msg):
        setattr(self, name, msg)
        self.received[name] = time.monotonic()
        if name == 'route':
            self.route_received_ros = self.get_clock().now().nanoseconds*1e-9

    def receive_odom(self, msg):
        wall = time.monotonic()
        stamp = msg.header.stamp
        header_ns = stamp.sec*1_000_000_000 + stamp.nanosec
        previous = self.odom
        seq = previous.sequence + 1 if previous else 1
        discontinuity = previous.discontinuity_sequence if previous else 0
        if previous and (wall - previous.callback_monotonic >= 1. or header_ns < previous.header_ns):
            discontinuity = seq
        advanced = (previous.advanced_monotonic if previous and header_ns == previous.header_ns
                    else wall)
        receipt = OdomReceipt(seq, header_ns, self.get_clock().now().nanoseconds,
                              time.time_ns(), wall, advanced, discontinuity)
        # One immutable snapshot links the source stamp to its callback and gap history.
        self.odom = receipt
        self.odom_writer.writerow(receipt)

    def fresh(self, name, seconds=1.):
        if name == 'odom':
            receipt = self.odom
            if receipt is None:
                return False
            now = time.monotonic()
            header_age = (self.get_clock().now().nanoseconds - receipt.header_ns)*1e-9
            callback_age = now - receipt.callback_monotonic
            progress_age = now - receipt.advanced_monotonic
            continuous = (self.arm_odom_sequence is None
                          or receipt.discontinuity_sequence <= self.arm_odom_sequence)
            self.checked_odom_sequence = receipt.sequence
            self.report['odometry_check'] = dict(sequence=receipt.sequence, monotonic=now,
                header_age_s=header_age, callback_age_s=callback_age, progress_age_s=progress_age,
                stream_continuous=continuous)
            return (continuous and 0 <= callback_age < seconds and 0 <= progress_age < seconds
                    and abs(header_age) < seconds)
        return time.monotonic()-self.received.get(name, -math.inf) < seconds

    def startup_status(self, state, t):
        # Log transitions only, not every 50 ms while the manager resets/plans.
        if state == self.startup_state:
            return
        self.startup_state = state
        evidence = dict(ros_time_s=t, red_detection_time=self.sequence.events['red_detection_time'],
            route_uuid=bytes(self.route.uuid.uuid).hex() if self.route else None,
            route_stamp_s=stamp_seconds(self.route.header.stamp) if self.route else None,
            trajectory_stamp_s=stamp_seconds(self.trajectory.header.stamp) if self.trajectory else None,
            route_received_ros_s=self.route_received_ros,
            route_received_wall_s=self.received.get('route'),
            trajectory_received_wall_s=self.received.get('trajectory'))
        self.get_logger().info(f'{state}: {evidence}')
        if state == 'SIGNAL_ROUTE_ARMED':
            self.report['route_arm'] = evidence

    def save(self):
        (self.folder/'traffic_signal_validation.yaml').write_text(yaml.safe_dump(self.report, sort_keys=False))
        if self.csv_file:
            self.csv_file.flush()

    def finish(self, status, reason):
        self.report.update(status=status, reason=reason, **self.sequence.events,
            planned_stop_verified=self.stop_seen, stop_constraint_removed=self.clear_seen,
            carla_red_to_autoware_red=self.red_seen, carla_green_to_autoware_green=self.green_seen,
            red_overshoot=self.sequence.overshoot, stop_line_crossing_green=self.crossed_main,
            signal_2395_green_pass=self.crossed_second,
            minimum_red_stop_line_distance_m=(self.sequence.minimum_remaining
                if math.isfinite(self.sequence.minimum_remaining) else None), route_uuid=self.route_uuid)
        self.done = True
        self.get_logger().info(f'{status}: {reason}')
        self.save()

    def close(self):
        if self.override:
            self.report['restoration_errors'] = self.override.restore()
            if self.report['restoration_errors']:
                self.report['status'] = 'FAILED'
                self.report['reason'] = 'Signal restoration failed; see restoration_errors'
        if not self.done:
            self.report.update(status='INTERRUPTED', reason='Interrupted before validation completed')
        self.save()
        if self.csv_file:
            self.csv_file.close()
        self.odom_file.close()
        self.timer_file.close()

    def tick(self):
        if self.done:
            return
        entry = time.monotonic()
        ros_ns = self.get_clock().now().nanoseconds
        before = self.odom
        try:
            self.sample()
        except Exception as error:
            self.finish('FAILED', str(error))
        finally:
            after = self.odom
            self.timer_writer.writerow((entry, time.monotonic(), ros_ns,
                before.sequence if before else None, after.sequence if after else None))

    def sample(self):
        import carla
        wall = time.monotonic()
        if wall-self.start_wall > self.get_parameter('timeout_s').value:
            raise RuntimeError('Validation timed out (including READY/experiment wait)')
        if self.override is None:
            if not self.bridge_ready or not self.fresh('bridge', 3):
                return
            self.client = carla.Client(self.get_parameter('host').value, self.get_parameter('port').value)
            self.client.set_timeout(1.)
            self.world = self.client.get_world()
            # A new client has no actor cache until its first streamed frame.
            # Wait for the existing interface; this helper must never tick it.
            snapshot_ready(self.world)
            self.targets = discover(self.world, self.document)
            self.override = SignalOverride(self.world, self.targets, carla.TrafficLightState.Red, carla.TrafficLightState.Green)
            self.override.start()
            # CARLA getters read the last streamed frame. A just-issued setter
            # is visible only after a subsequent simulation snapshot arrives.
            self.signal_change_deadline = time.monotonic()+2.
            self.report['runtime_actor_ids'] = {k: v.id for k, v in self.targets.items()}
            self.get_logger().info('Signals set: waiting for bridge RED/GREEN receipt before READY')
            return
        t = self.get_clock().now().nanoseconds*1e-9
        if self.last_clock is not None and t < self.last_clock:
            raise RuntimeError('Simulation clock moved backwards')
        if t != self.last_clock:
            self.last_clock, self.last_clock_wall = t, wall
        if wall-self.last_clock_wall > 5:
            raise RuntimeError('Simulation clock stopped')
        if not self.bridge_ready or not self.fresh('bridge', 3):
            raise RuntimeError('Bridge readiness lost')
        if self.client.get_world().id != self.world.id:
            raise RuntimeError('CARLA world changed during validation')
        actual = {k: v.get_state() for k, v in self.targets.items()}
        expected = carla.TrafficLightState.Red if self.sequence.phase == 'RED' else carla.TrafficLightState.Green
        if actual['2413'] != expected or actual['2395'] != carla.TrafficLightState.Green:
            if wall < self.signal_change_deadline:
                return
            raise RuntimeError(f'Test signal state mismatch: expected 2413={expected}, 2395=Green; got {actual}')
        self.signal_change_deadline = 0.
        colors = {g.traffic_light_group_id: g.elements[0].color for g in self.signals.traffic_light_groups if g.elements} if self.signals else {}
        signal_fresh = self.fresh('signals') and 0 <= t-stamp_seconds(self.signals.stamp) < 1
        red_evidence = signal_fresh and colors.get(self.reg_ids['2413']) == TrafficLightElement.RED
        green_evidence = signal_fresh and colors.get(self.reg_ids['2413']) == TrafficLightElement.GREEN
        second_green = signal_fresh and colors.get(self.reg_ids['2395']) == TrafficLightElement.GREEN
        if red_evidence and second_green and not self.red_seen:
            self.red_seen = True
            self.sequence.events['red_detection_time'] = t
            self.get_logger().info('READY: 2413 RED + 2395 GREEN received. Start one Stock experiment now.')
        if not self.red_seen:
            return
        if self.route_uuid is None:
            # The manager owns reset/route/engage. Cached planning messages are
            # not active-driving evidence; the global timeout still bounds WAIT.
            if (self.route is None
                    or stamp_seconds(self.route.header.stamp) < self.sequence.events['red_detection_time']):
                self.startup_status('WAITING_FOR_NEW_ROUTE', t)
                return
            if self.odom is None or not self.fresh('odom'):
                self.startup_status('WAITING_FOR_FRESH_ODOMETRY', t)
                return
            if (self.trajectory is None or not self.fresh('trajectory', 2)
                    or len(self.trajectory.points) < 2):
                self.startup_status('WAITING_FOR_FRESH_TRAJECTORY', t)
                return
            # LaneletRoute carries the request stamp; Trajectory has no UUID and
            # preserves the upstream planning stamp through the smoother. Require
            # both a later callback and planning at/after observing this route:
            # an old plan delivered late (or re-published) cannot arm this run.
            trajectory_stamp = stamp_seconds(self.trajectory.header.stamp)
            if (self.received.get('trajectory', -math.inf) <= self.received.get('route', math.inf)
                    or self.route_received_ros is None
                    or trajectory_stamp < max(stamp_seconds(self.route.header.stamp), self.route_received_ros)):
                self.startup_status('WAITING_FOR_TRAJECTORY_AFTER_ROUTE', t)
                return
            if not 0 <= t-trajectory_stamp < 2:
                self.startup_status('WAITING_FOR_FRESH_TRAJECTORY', t)
                return
        else:
            # After arm, loss of a stream or route continuity is a real failure.
            if self.route is None:
                raise RuntimeError('Route missing after arm')
            if bytes(self.route.uuid.uuid).hex() != self.route_uuid:
                raise RuntimeError('Route UUID changed: restart must not reset route')
            if self.odom is None or not self.fresh('odom'):
                raise RuntimeError('Odometry stream stale or missing after arm')
            if self.trajectory is None or not self.fresh('trajectory', 2):
                raise RuntimeError('Trajectory stream stale or missing after arm')
        route_uuid = bytes(self.route.uuid.uuid).hex()
        lanes = {p.id for s in self.route.segments for p in s.primitives}
        if not {s['lanelet_id'] for s in self.document['signals']} <= lanes:
            # Before experiment starts a previous route can be transiently latched.
            if self.route_uuid is None:
                self.startup_status('WAITING_FOR_MAPPED_SIGNAL_ROUTE', t)
                return
            raise RuntimeError('Route no longer contains both mapped signal lanes')
        if self.route_uuid is None:
            self.route_uuid = route_uuid
            self.arm_odom_sequence = self.checked_odom_sequence
            self.startup_status('SIGNAL_ROUTE_ARMED', t)
        if self.ego is None:
            egos = [a for a in self.world.get_actors().filter('vehicle.*')
                    if a.attributes.get('role_name') == self.get_parameter('role_name').value]
            if len(egos) != 1:
                raise RuntimeError('Expected one ego actor')
            self.ego = egos[0]
        transform = self.ego.get_transform()
        position = dict(x=transform.location.x, y=-transform.location.y)
        hit = project(position, self.path)
        if not self.start_observed:
            if hit['s_m'] > 5 or hit['error_m'] > 2:
                raise RuntimeError('Full-route validation must begin near candidate START')
            self.start_observed = True
        if hit['error_m'] > 3.5:
            raise RuntimeError('Ego departed candidate geometry by more than one lane width')
        front_s = max(project(dict(x=v.x, y=-v.y), self.path)['s_m']
                      for v in self.ego.bounding_box.get_world_vertices(transform))
        remaining = self.stop_s['2413']-front_s
        velocity = self.ego.get_velocity()
        speed = math.sqrt(velocity.x**2+velocity.y**2+velocity.z**2)
        trajectory_points = [(project(dict(x=p.pose.position.x, y=p.pose.position.y), self.path),
                              p.longitudinal_velocity_mps) for p in self.trajectory.points]
        nearby = [(p, v) for p, v in trajectory_points
                  if self.stop_s['2413']-12 < p['s_m'] < self.stop_s['2413']+2 and p['error_m'] < 2]
        planned_stop = any(abs(v) < .05 for p, v in nearby)
        if self.sequence.phase == 'RED':
            self.stop_seen |= bool(planned_stop and red_evidence and hit['s_m'] > 30)
            if self.sequence.red_sample(t, remaining, speed,
                    self.stop_seen and red_evidence and second_green and planned_stop):
                self.targets['2413'].set_state(carla.TrafficLightState.Green)
                self.signal_change_deadline = time.monotonic()+2.
                self.get_logger().info('Stable stop confirmed: 2413 GREEN; keeping the same route')
        else:
            self.green_seen |= bool(green_evidence and stamp_seconds(self.signals.stamp) >= self.sequence.events['green_transition_time'])
            fresh_trajectory = stamp_seconds(self.trajectory.header.stamp) >= self.sequence.events['green_transition_time']
            future = [(p, v) for p, v in nearby if p['s_m'] > hit['s_m']+.5]
            spans_stop = any(p['s_m'] >= self.stop_s['2413'] for p, _ in future)
            self.clear_seen |= bool(self.green_seen and fresh_trajectory and spans_stop
                                    and future and all(v > .3 for _, v in future))
            if self.green_seen and speed > .3 and 'restart_time' not in self.sequence.events:
                self.sequence.events.update(restart_time=t, restart_latency_s=t-self.sequence.events['green_transition_time'])
            if remaining < 0:
                if not self.green_seen:
                    raise RuntimeError('Crossed 2413 without published GREEN evidence')
                self.crossed_main = True
            if front_s >= self.stop_s['2395'] and not self.crossed_second:
                if not second_green:
                    raise RuntimeError('Crossed 2395 without fresh GREEN evidence')
                self.crossed_second = True
        distance = math.hypot(position['x']-self.goal['x'], position['y']-self.goal['y'])
        angle = abs((-math.radians(transform.rotation.yaw)-self.goal['yaw']+math.pi) % (2*math.pi)-math.pi)
        if distance < 1.5 and speed < .15 and angle < .2:
            if self.goal_since is None:
                self.goal_since = t
            if t-self.goal_since >= 1:
                self.report.update(parking_approach_reached=True, terminal_error_m=distance, terminal_speed_mps=speed)
                passed = (self.stop_seen and self.clear_seen and self.red_seen and self.green_seen
                          and self.crossed_main and self.crossed_second and 'restart_time' in self.sequence.events)
                self.finish('TRAFFIC_SIGNAL_VERIFIED' if passed else 'FAILED',
                            'Parking Approach stopped; all signal checks passed' if passed else 'Goal reached but signal evidence incomplete')
        else:
            self.goal_since = None
        self.writer.writerow(dict(t=t, phase=self.sequence.phase, state_2413=str(actual['2413']),
            state_2395=str(actual['2395']), publish_id_2413=self.reg_ids['2413'], publish_id_2395=self.reg_ids['2395'],
            base_s_m=hit['s_m'], remaining_m=remaining, speed_mps=speed, trajectory_stop=planned_stop,
            signal_fresh=signal_fresh, route_uuid=route_uuid))
        if wall-self.last_log > 1:
            self.last_log = wall
            self.get_logger().info(f"2413={actual['2413']} 2395={actual['2395']} remaining={remaining:.2f}m speed={speed:.3f}m/s")
            self.save()


def main(args=None):
    rclpy.init(args=args, signal_handler_options=SignalHandlerOptions.NO)
    node = None
    executor = None
    stop = False
    def interrupted(*_):
        nonlocal stop
        stop = True
    old = {s: signal.signal(s, interrupted) for s in (signal.SIGINT, signal.SIGTERM)}
    try:
        node = TestController()
        executor = MultiThreadedExecutor(num_threads=2)
        executor.add_node(node)
        while rclpy.ok() and not stop and not node.done:
            executor.spin_once(timeout_sec=.1)
    finally:
        if executor:
            executor.shutdown()
        if node:
            node.close()
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
        for s, handler in old.items():
            signal.signal(s, handler)
    return 0 if node and node.report.get('status') == 'TRAFFIC_SIGNAL_VERIFIED' else 2
