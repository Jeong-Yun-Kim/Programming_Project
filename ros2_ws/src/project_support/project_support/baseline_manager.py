"""Scenario/RViz route lifecycle using the original AUTO gate + engage path."""
import json
import fcntl
import math
import os
import signal
import time
import uuid
from pathlib import Path

import rclpy
from rclpy.clock import Clock, ClockType
from rclpy.node import Node
from rclpy.qos import QoSProfile, DurabilityPolicy
from rclpy.signals import SignalHandlerOptions
from autoware_adapi_v1_msgs.msg import RouteState
from autoware_adapi_v1_msgs.srv import ClearRoute, SetRoutePoints
from autoware_planning_msgs.msg import LaneletRoute, Trajectory
from autoware_vehicle_msgs.msg import Engage, SteeringReport
from geometry_msgs.msg import Pose, PoseStamped
from nav_msgs.msg import Odometry
from std_msgs.msg import String
from std_srvs.srv import SetBool, Trigger
from tier4_control_msgs.msg import GateMode

from project_support.baseline_logger import quaternion_to_yaw, wrap_angle
from project_support.scenarios import load_scenario, safe_name, write_json


def pose_message(values):
    pose = Pose()
    pose.position.x, pose.position.y, pose.position.z = (float(values[k]) for k in ('x', 'y', 'z'))
    pose.orientation.z = math.sin(values['yaw'] / 2)
    pose.orientation.w = math.cos(values['yaw'] / 2)
    return pose


def stamp_seconds(stamp):
    return stamp.sec + stamp.nanosec * 1e-9


class BaselineManager(Node):
    def __init__(self):
        super().__init__('baseline_manager')
        self.owner_lock = (Path('/tmp') / f'project_support_manager_{os.getuid()}_{os.environ.get("ROS_DOMAIN_ID", "0")}.lock').open('w')
        try:
            fcntl.flock(self.owner_lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
        except BlockingIOError as exc:
            raise RuntimeError('Another baseline manager owns this ROS domain; stop it before attaching a batch') from exc
        defaults = dict(goal_mode='scenario', scenario='straight_30m', scenarios_file='',
                        controller_name='stock', runs=1, auto_engage=True,
                        carla_host='localhost', carla_port=2000, settle_s=3.0,
                        preparation_timeout_s=90.0, run_timeout_s=120.0,
                        steering_reset_tolerance_rad=0.03, steering_reset_timeout_s=5.0,
                        goal_position_tolerance_m=-1.0, goal_yaw_tolerance_deg=-1.0,
                        goal_speed_tolerance_mps=-1.0, goal_hold_s=1.0, goal_brake_hold=False,
                        exit_when_done=False, goal_topic='/planning/mission_planning/goal')
        for key, value in defaults.items():
            self.declare_parameter(key, value)
        self.config = {key: self.get_parameter(key).value for key in defaults}
        self.mode = self.config['goal_mode']
        if self.mode not in ('scenario', 'rviz') or self.config['runs'] < 1:
            raise ValueError('goal_mode must be scenario/rviz and runs must be positive')
        safe_name(self.config['controller_name'])
        self.scenario = load_scenario(self.config['scenarios_file'], self.config['scenario'])
        # Unspecified road tolerances come from YAML; explicit overrides win.
        goal_defaults = dict(goal_position_tolerance_m=0.30, goal_yaw_tolerance_deg=3.0,
                             goal_speed_tolerance_mps=0.10)
        if self.mode == 'scenario':
            goal_defaults = dict(
                goal_position_tolerance_m=self.scenario['goal_position_tolerance_m'],
                goal_yaw_tolerance_deg=math.degrees(self.scenario['goal_yaw_tolerance_rad']),
                goal_speed_tolerance_mps=self.scenario['stopped_speed_mps'])
        for key, value in goal_defaults.items():
            if self.config[key] == -1.0:
                self.config[key] = value
        for key in ('steering_reset_tolerance_rad', 'steering_reset_timeout_s',
                    'goal_position_tolerance_m', 'goal_yaw_tolerance_deg',
                    'goal_speed_tolerance_mps', 'goal_hold_s'):
            if not math.isfinite(self.config[key]) or self.config[key] <= 0:
                raise ValueError(f'{key} must be finite and positive')
        self.goal = self.scenario['goal_pose']
        self.pending_goal = None
        self.odom = self.trajectory = self.route = None
        self.odom_wall = 0.0
        self.steering = None
        self.steering_wall = 0.0
        self.neutral_since = self.neutral_sample_ros = None
        self.steering_reset_enabled = False
        self.steering_reset_future = None
        self.last_neutral_log = 0.0
        self.goal_sample_ros = None
        self.goal_brake_future = None
        self.completion_target = None
        self.route_state = RouteState.UNKNOWN
        self.gate_engaged = False
        self.state = 'WAIT_GOAL' if self.mode == 'rviz' else 'IDLE'
        self.state_wall = time.monotonic()
        self.completed = self.failures = 0
        self.done = False
        self.future = self.token = self.log_event = self.logger_ack = None
        self.next_retry = self.last_log_publish = 0.0
        self.stopped_since = self.goal_since = None
        self.vehicle = self.world = None
        self.engage_ros = self.accepted_route_uuid = self.result = None
        self.last_csv = None
        qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(Odometry, '/localization/kinematic_state', self.on_odometry, 10)
        self.create_subscription(SteeringReport, '/vehicle/status/steering_status', self.on_steering, 10)
        self.create_subscription(Trajectory, '/planning/trajectory', self.on_trajectory, 10)
        self.create_subscription(LaneletRoute, '/planning/mission_planning/route', self.on_route, qos)
        self.create_subscription(RouteState, '/api/routing/state', self.on_route_state, qos)
        self.create_subscription(Engage, '/api/autoware/get/engage', self.on_engage, qos)
        self.create_subscription(String, '/experiment/logger_ack', self.on_ack, qos)
        if self.mode == 'rviz':
            self.create_subscription(PoseStamped, self.config['goal_topic'], self.on_goal, 10)
        self.route_client = self.create_client(SetRoutePoints, '/api/routing/set_route_points')
        self.clear_client = self.create_client(ClearRoute, '/api/routing/clear_route')
        if self.config['goal_brake_hold']:
            self.goal_brake_client = self.create_client(
                Trigger, '/vehicle_cmd_gate/service/external_emergency_stop')
        self.steering_reset_client = self.create_client(
            SetBool, '/carla/steering_reset')
        self.gate_mode_pub = self.create_publisher(GateMode, '/control/gate_mode_cmd', 10)
        self.engage_pub = self.create_publisher(Engage, '/autoware/engage', 10)
        self.log_pub = self.create_publisher(String, '/experiment/log_event', qos)
        # A wall timer also detects a stalled simulation clock.
        self.timer = self.create_timer(0.1, self.update, clock=Clock(clock_type=ClockType.STEADY_TIME))
        self.get_logger().info(f'Baseline manager: {self.mode}, scenario={self.config["scenario"]}')
        if self.mode == 'rviz':
            self.get_logger().info(f'Waiting for map-frame PoseStamped on {self.config["goal_topic"]}')

    def ros_time(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def transition(self, state):
        self.state, self.state_wall, self.next_retry = state, time.monotonic(), 0.0
        self.get_logger().info(f'Run {self.completed + 1}: {state}')

    def on_odometry(self, msg):
        self.odom, self.odom_wall = msg, time.monotonic()
        # Evaluate every measured sample, including excursions between wall timer ticks.
        if self.state == 'DRIVING':
            self.check_goal(msg)

    def on_steering(self, msg):
        previous_wall = self.steering_wall
        self.steering, self.steering_wall = msg, time.monotonic()
        if self.state in ('NEUTRAL', 'SETTLE', 'ROUTE', 'TRAJECTORY', 'LOGGER_RECORD'):
            sample = stamp_seconds(msg.stamp)
            previous = self.neutral_sample_ros
            self.neutral_sample_ros = sample
            if (not self.steering_neutral() or not self.preparation_stopped()
                    or (previous is not None and sample <= previous)):
                self.neutral_since = None
            elif (self.neutral_since is None or previous is None
                  or sample-previous >= 0.5 or self.steering_wall-previous_wall >= 0.5):
                self.neutral_since = sample

    def on_trajectory(self, msg):
        self.trajectory = msg

    def on_route(self, msg):
        self.route = msg

    def on_route_state(self, msg):
        self.route_state = msg.state

    def on_engage(self, msg):
        self.gate_engaged = msg.engage

    def on_ack(self, msg):
        try:
            ack = json.loads(msg.data)
            if ack.get('token') == self.token:
                self.logger_ack = ack
        except ValueError:
            self.get_logger().error('Invalid logger acknowledgement')

    def on_goal(self, msg):
        p, q = msg.pose.position, msg.pose.orientation
        values = [p.x, p.y, p.z, q.x, q.y, q.z, q.w]
        norm = math.sqrt(q.x*q.x + q.y*q.y + q.z*q.z + q.w*q.w)
        if msg.header.frame_id != 'map' or not all(math.isfinite(v) for v in values) or abs(norm-1) > 0.01:
            self.get_logger().error('Rejected RViz goal: require frame_id=map and finite pose/unit quaternion')
            return
        self.pending_goal = dict(x=p.x, y=p.y, z=p.z, yaw=quaternion_to_yaw(q))
        self.get_logger().info(f'RViz goal queued: {self.pending_goal}')

    def command_engage(self, enabled):
        gate = GateMode()
        gate.data = GateMode.AUTO
        self.gate_mode_pub.publish(gate)
        msg = Engage()
        msg.stamp = self.get_clock().now().to_msg()
        msg.engage = enabled
        self.engage_pub.publish(msg)

    def log_command(self, command, **extra):
        self.logger_ack = None
        self.log_event = dict(token=self.token, command=command, **extra)
        self.publish_log_event()

    def publish_log_event(self):
        self.log_pub.publish(String(data=json.dumps(self.log_event)))
        self.last_log_publish = time.monotonic()

    def acknowledged(self, command):
        return self.logger_ack and self.logger_ack.get('command') == command

    def begin(self):
        if self.pending_goal is not None:
            self.goal, self.pending_goal = self.pending_goal, None
        self.token = str(uuid.uuid4())
        self.last_csv = None
        self.engage_ros = self.result = self.goal_since = self.stopped_since = None
        self.goal_sample_ros = None
        self.goal_brake_future = None
        self.completion_target = None
        self.accepted_route_uuid = None
        self.old_route_uuid = bytes(self.route.uuid.uuid) if self.route else None
        self.preparation_wall = time.monotonic()
        self.log_command('begin', controller=self.config['controller_name'],
                         scenario=self.config['scenario'] if self.mode == 'scenario' else 'rviz',
                         goal=self.goal, start=self.scenario['start_pose'] if self.mode == 'scenario' else None,
                         goal_mode=self.mode, thresholds=self.thresholds(),
                         scenario_definition=self.scenario if self.mode == 'scenario' else None,
                         run_timeout_s=self.config['run_timeout_s'])
        self.transition('LOGGER_BEGIN')

    def thresholds(self):
        return dict(position_m=self.config['goal_position_tolerance_m'],
                    yaw_rad=math.radians(self.config['goal_yaw_tolerance_deg']),
                    speed_mps=self.config['goal_speed_tolerance_mps'],
                    hold_s=self.config['goal_hold_s'])

    def check_goal(self, msg):
        sample_ros = stamp_seconds(msg.header.stamp)
        # A repeated/stale sample cannot accumulate hold time. Gaps break continuity.
        if (sample_ros < self.engage_ros or
                (self.goal_sample_ros is not None and
                 (sample_ros <= self.goal_sample_ros or sample_ros-self.goal_sample_ros > 0.5))):
            self.goal_since = None
        previous = self.goal_sample_ros
        self.goal_sample_ros = sample_ros
        if sample_ros < self.engage_ros or (previous is not None and sample_ros <= previous):
            return
        p = msg.pose.pose
        thresholds = self.thresholds()
        target = self.completion_target
        position = math.hypot(p.position.x-target['x'], p.position.y-target['y'])
        yaw = abs(wrap_angle(quaternion_to_yaw(p.orientation)-target['yaw']))
        speed = abs(msg.twist.twist.linear.x)
        arrived = (position <= thresholds['position_m'] and yaw <= thresholds['yaw_rad']
                   and speed <= thresholds['speed_mps'])
        self.goal_since = (self.goal_since if self.goal_since is not None else sample_ros) if arrived else None

    def steering_neutral(self):
        return (self.steering is not None and time.monotonic()-self.steering_wall < 0.5
                and stamp_seconds(self.steering.stamp) > self.reset_ros
                and 0 <= self.ros_time()-stamp_seconds(self.steering.stamp) < 0.5
                and abs(self.steering.steering_tire_angle) <= self.config['steering_reset_tolerance_rad'])

    def preparation_stopped(self):
        return (not self.gate_engaged and self.odom is not None
                and time.monotonic()-self.odom_wall < 0.5
                and abs(self.odom.twist.twist.linear.x) < 0.05
                and self.vehicle is not None and self.vehicle.get_velocity().length() < 0.05)

    def steering_stable(self):
        return (self.preparation_stopped() and self.steering_neutral()
                and self.neutral_since is not None and self.neutral_sample_ros is not None
                and self.neutral_sample_ros-self.neutral_since >= 0.5)

    def steering_reset_mode(self, enabled):
        """Ask the sole CARLA control owner to hold neutral during preparation."""
        if self.steering_reset_future is not None:
            if not self.steering_reset_future.done():
                if time.monotonic()-self.steering_reset_request_wall > 5.0:
                    raise RuntimeError('CARLA steering reset service response timeout')
                return False
            future, self.steering_reset_future = self.steering_reset_future, None
            response = future.result()
            if not response.success:
                raise RuntimeError(f'CARLA steering reset rejected: {response.message}')
            self.steering_reset_enabled = self.steering_reset_requested
        if self.steering_reset_enabled == enabled:
            return True
        if self.steering_reset_client.service_is_ready():
            self.steering_reset_requested = enabled
            self.steering_reset_request_wall = time.monotonic()
            self.steering_reset_future = self.steering_reset_client.call_async(
                SetBool.Request(data=enabled))
        return False

    def steering_diagnostics(self):
        stamp = stamp_seconds(self.steering.stamp) if self.steering else float('nan')
        angle = self.steering.steering_tire_angle if self.steering else float('nan')
        report_age = time.monotonic()-self.steering_wall if self.steering else float('inf')
        speed = abs(self.odom.twist.twist.linear.x) if self.odom else float('nan')
        try:
            velocity = self.vehicle.get_velocity()
            carla_velocity = f'({velocity.x:.6f},{velocity.y:.6f},{velocity.z:.6f})'
            carla_speed = velocity.length()
        except Exception:
            carla_velocity, carla_speed = 'unavailable', float('nan')
        return (f'angle={angle:.6f} rad, report_age={report_age:.3f} s, '
                f'speed={speed:.6f} m/s, gate_engaged={self.gate_engaged}, '
                f'reset_age={self.ros_time()-self.reset_ros:.3f} s, '
                f'report_stamp={stamp:.9f}, report_ros_age={self.ros_time()-stamp:.3f} s, '
                f'reset_ros={self.reset_ros:.9f}, carla_velocity={carla_velocity} m/s, '
                f'carla_speed={carla_speed:.6f} m/s')

    def reset_vehicle(self):
        import carla
        if (self.gate_engaged or self.odom is None or time.monotonic()-self.odom_wall >= 0.5
                or abs(self.odom.twist.twist.linear.x) >= 0.05):
            raise RuntimeError('Vehicle must be stopped and disengaged before reset')
        if self.world is None:
            self.carla_client = carla.Client(self.config['carla_host'], self.config['carla_port'])
            self.carla_client.set_timeout(2.0)
            self.world = self.carla_client.get_world()
            # A new CARLA client has an empty actor cache until its first
            # snapshot. Wait for the existing interface's tick; never tick here.
            if self.world.get_snapshot().frame == 0:
                self.world.wait_for_tick(1.0)
        map_name = self.world.get_map().name.rsplit('/', 1)[-1]
        if map_name not in ('Town05', 'Town05_Opt'):
            raise RuntimeError(f'Expected Town05, got {map_name}')
        vehicles = [a for a in self.world.get_actors().filter('vehicle.*')
                    if a.attributes.get('role_name') == 'ego_vehicle']
        if len(vehicles) != 1 or vehicles[0].type_id != self.scenario['vehicle']:
            raise RuntimeError('Expected exactly one ego_vehicle: vehicle.lincoln.mkz_2020')
        self.vehicle = vehicles[0]
        if self.vehicle.get_velocity().length() >= 0.05:
            raise RuntimeError('CARLA vehicle must be stopped before reset')
        if self.mode == 'scenario':
            p = self.scenario['start_pose']
            self.vehicle.set_transform(carla.Transform(
                carla.Location(x=p['x'], y=-p['y'], z=p['z']),
                carla.Rotation(yaw=-math.degrees(p['yaw']))))
        self.vehicle.set_target_velocity(carla.Vector3D())
        self.vehicle.set_target_angular_velocity(carla.Vector3D())
        # The interface remains the sole CARLA tick/control owner.
        self.reset_ros = self.ros_time()
        self.reset_wall = time.monotonic()
        self.steering = None
        self.neutral_since = self.neutral_sample_ros = None
        self.trajectory = None

    def freeze_completion_target(self):
        # A terminal zero-velocity tail can extend beyond the actual stop point.
        # Its first near-zero point is the stop; a cropped trajectory uses the
        # accepted route goal instead of a temporary stop short of the goal.
        pose = self.route.goal_pose
        source = 'accepted_route_goal'
        stop = None
        for point in reversed(self.trajectory.points):
            if abs(point.longitudinal_velocity_mps) > 0.01:
                break
            stop = point.pose
        if stop is not None and math.hypot(
                stop.position.x-pose.position.x, stop.position.y-pose.position.y) <= 2.0:
            pose, source = stop, 'trajectory_terminal_stop'
        self.completion_target = dict(
            x=pose.position.x, y=pose.position.y, z=pose.position.z,
            yaw=quaternion_to_yaw(pose.orientation), source=source)
        self.get_logger().info(
            f'Completion target fixed: {self.completion_target}; requested goal: {self.goal}')

    def trajectory_ready(self):
        if self.route is None or self.trajectory is None or len(self.trajectory.points) < 2:
            return False
        route_uuid = bytes(self.route.uuid.uuid)
        if route_uuid == self.old_route_uuid:
            return False
        goal = self.route.goal_pose.position
        if math.hypot(goal.x-self.goal['x'], goal.y-self.goal['y']) > 2.0:
            return False
        if stamp_seconds(self.trajectory.header.stamp) < self.route_accepted_ros + 0.3:
            return False
        p = self.odom.pose.pose.position
        nearest = min(math.hypot(t.pose.position.x-p.x, t.pose.position.y-p.y)
                      for t in self.trajectory.points)
        if nearest > 3.0 or not any(t.longitudinal_velocity_mps > 0.1 for t in self.trajectory.points):
            return False
        self.accepted_route_uuid = route_uuid
        if self.completion_target is None:
            self.freeze_completion_target()
        return True

    def finish(self, success, reason):
        if self.state in ('LOGGER_FINISH', 'CLEANUP_STOP', 'CLEANUP_CLEAR', 'DONE', 'WAIT_GOAL', 'IDLE'):
            return
        self.command_engage(False)
        self.result = dict(status='success' if success else 'failed', reason=reason,
                           completion_time_s=self.ros_time()-self.engage_ros if self.engage_ros is not None else None,
                           finish_ros_time_s=self.ros_time(), completion_target=self.completion_target)
        self.log_command('finish', **self.result)
        self.transition('LOGGER_FINISH')

    def request(self, client, request):
        if self.future is None and client.service_is_ready() and time.monotonic() >= self.next_retry:
            self.future = client.call_async(request)
            self.future_wall = time.monotonic()

    def response(self):
        if self.future is None or not self.future.done():
            return None
        future, self.future = self.future, None
        return future.result().status

    def update(self):
        try:
            self.step()
        except Exception as exc:
            self.get_logger().error(f'{self.state}: {type(exc).__name__}: {exc}')
            if self.state.startswith('CLEANUP'):
                self.abort_cleanup(str(exc))
            else:
                self.finish(False, f'{self.state}: {exc}')

    def step(self):
        now = time.monotonic()
        age = now - self.state_wall
        if self.state in ('WAIT_GOAL', 'IDLE'):
            if self.mode == 'scenario' or self.pending_goal is not None:
                self.begin()
            return
        if self.state == 'DONE':
            self.command_engage(False)
            self.steering_reset_mode(False)
            return
        if self.log_event and self.state.startswith('LOGGER_') and now-self.last_log_publish > 1:
            self.publish_log_event()
        if self.state.startswith('LOGGER_') and age > 15:
            self.command_engage(False)
            self.abort_cleanup('Logger acknowledgement timeout; protecting run boundaries')
            return
        if self.logger_ack and self.logger_ack.get('command') == 'error':
            self.command_engage(False)
            self.abort_cleanup(f'Logger error: {self.logger_ack["error"]}')
            return
        preparing = self.state in ('LOGGER_BEGIN', 'STOP', 'CLEAR', 'RESET', 'NEUTRAL', 'SETTLE', 'ROUTE', 'TRAJECTORY', 'LOGGER_RECORD')
        if not preparing and self.state != 'DRIVING':
            if not self.steering_reset_mode(False):
                return
        if self.state in ('NEUTRAL', 'SETTLE', 'ROUTE', 'TRAJECTORY', 'LOGGER_RECORD'):
            self.command_engage(False)
        if preparing and now-self.preparation_wall > self.config['preparation_timeout_s']:
            self.finish(False, f'preparation_timeout:{self.state}')
            return
        if self.future is not None and now-self.future_wall > 15 and not self.future.done():
            if preparing:
                self.finish(False, 'route_service_timeout')
                return
            # Do not send a new mutating request while the old one may still execute.
            if self.state == 'CLEANUP_CLEAR':
                self.abort_cleanup('Unresolved route service request; session must be inspected')
                return
        if self.pending_goal is not None and preparing and self.future is None and self.state != 'LOGGER_BEGIN':
            self.finish(False, 'superseded_by_rviz_goal')
            return
        if self.state == 'LOGGER_BEGIN':
            self.command_engage(False)
            if self.acknowledged('begin'):
                self.transition('STOP')
            return
        fresh = self.odom is not None and now-self.odom_wall < 2
        stopped = fresh and abs(self.odom.twist.twist.linear.x) < 0.05 and not self.gate_engaged
        if self.state in ('STOP', 'CLEANUP_STOP'):
            self.command_engage(False)
            self.stopped_since = (self.stopped_since or now) if stopped else None
            if self.stopped_since and now-self.stopped_since >= 2:
                # Consume a late route response before issuing the cleanup clear.
                if self.future is not None and self.future.done():
                    self.response()
                self.transition('CLEAR' if self.state == 'STOP' else 'CLEANUP_CLEAR')
            elif self.state == 'CLEANUP_STOP' and age > 30:
                self.abort_cleanup('Vehicle did not stop / localization unavailable')
            return
        if self.state in ('CLEAR', 'CLEANUP_CLEAR'):
            self.command_engage(False)
            status = self.response()
            if status is not None:
                if status.success:
                    if self.state == 'CLEANUP_CLEAR':
                        self.complete_run()
                    else:
                        self.transition('RESET')
                    return
                self.get_logger().warning(f'Clear route rejected: {status.code}: {status.message}')
                self.next_retry = now + 2
            self.request(self.clear_client, ClearRoute.Request())
            if self.state == 'CLEANUP_CLEAR' and age > 30:
                self.abort_cleanup('clear_route timeout')
            return
        if self.state == 'RESET':
            self.command_engage(False)
            if not self.steering_reset_mode(True):
                return
            self.reset_vehicle()
            self.get_logger().info(f'Steering reset: {self.steering_diagnostics()}')
            self.transition('NEUTRAL')
            return
        if self.state == 'NEUTRAL':
            if self.steering_stable():
                self.get_logger().info(
                    f'Steering neutral: tire_angle={self.steering.steering_tire_angle:.6f} rad, '
                    f'hold={self.neutral_sample_ros-self.neutral_since:.3f} s, '
                    f'reset_wall_age={now-self.reset_wall:.3f} s, '
                    f'reset_ros_age={self.ros_time()-self.reset_ros:.3f} s')
                self.transition('SETTLE')
            elif now-self.reset_wall > self.config['steering_reset_timeout_s']:
                self.get_logger().error(f'Steering neutral timeout: {self.steering_diagnostics()}')
                self.finish(False, 'steering_reset_timeout')
            elif now-self.last_neutral_log >= 1.0:
                self.get_logger().info(f'Steering neutral waiting: {self.steering_diagnostics()}')
                self.last_neutral_log = now
            return
        if self.state == 'SETTLE':
            self.command_engage(False)
            if not self.steering_stable():
                self.transition('NEUTRAL')
                return
            if age < max(0.5, self.config['settle_s']) or not stopped:
                return
            if self.mode == 'scenario':
                p = self.odom.pose.pose
                start = self.scenario['start_pose']
                if stamp_seconds(self.odom.header.stamp) <= self.reset_ros:
                    return
                if math.hypot(p.position.x-start['x'], p.position.y-start['y']) > 0.5:
                    raise RuntimeError('Reset did not reach the configured start position')
                if abs(wrap_angle(quaternion_to_yaw(p.orientation)-start['yaw'])) > 0.05:
                    raise RuntimeError('Reset yaw does not match scenario')
                if self.vehicle.get_angular_velocity().length() > 0.1:
                    return
            self.transition('ROUTE')
            return
        if self.state == 'ROUTE':
            status = self.response()
            if status is not None:
                if status.success:
                    self.route_accepted_ros = self.ros_time()
                    self.trajectory = None
                    self.transition('TRAJECTORY')
                    return
                self.get_logger().error(f'Route rejected: code={status.code}, message={status.message}')
                if status.code in (SetRoutePoints.Response.ERROR_PLANNER_FAILED,
                                   SetRoutePoints.Response.ERROR_REROUTE_FAILED):
                    self.finish(False, f'invalid_goal:{status.code}:{status.message}')
                    return
                self.next_retry = now + 2
            req = SetRoutePoints.Request()
            req.header.stamp = self.get_clock().now().to_msg()
            req.header.frame_id = 'map'
            req.option.allow_goal_modification = self.mode == 'scenario'
            req.goal = pose_message(self.goal)
            req.waypoints = [pose_message(p) for p in self.scenario.get('waypoints', [])] if self.mode == 'scenario' else []
            self.request(self.route_client, req)
            return
        if self.state == 'TRAJECTORY':
            if fresh and self.trajectory_ready() and self.config['auto_engage']:
                self.engage_ros = self.ros_time()
                self.log_command('record', engage_ros_time_s=self.engage_ros)
                self.transition('LOGGER_RECORD')
            return
        if self.state == 'LOGGER_RECORD':
            if self.acknowledged('record'):
                if not self.steering_stable():
                    self.finish(False, 'steering_not_neutral_before_engage')
                    return
                if not self.steering_reset_mode(False):
                    return
                self.get_logger().info(
                    f'Run {self.completed + 1} start steering neutral: '
                    f'tire_angle={self.steering.steering_tire_angle:.6f} rad')
                self.transition('DRIVING')
            return
        if self.state == 'DRIVING':
            if self.pending_goal is not None:
                self.finish(False, 'superseded_by_rviz_goal')
                return
            if not fresh:
                self.finish(False, 'odometry_lost')
                return
            elapsed = self.ros_time()-self.engage_ros
            if elapsed > self.config['run_timeout_s'] or age > self.config['run_timeout_s']*4 + 30:
                self.finish(False, 'driving_timeout')
                return
            if bytes(self.route.uuid.uuid) != self.accepted_route_uuid:
                self.finish(False, 'route_changed_externally')
                return
            self.command_engage(True)
            thresholds = self.thresholds()
            goal_fresh = (self.goal_since is not None and now-self.odom_wall < 0.5
                          and 0 <= self.ros_time()-self.goal_sample_ros < 0.5)
            if self.config.get('goal_brake_hold', False) and goal_fresh:
                # Main NMPC opts in only at its accepted final road goal. Keep
                # Road ownership while the existing gate holds the measured stop;
                # the ordinary per-odometry strict hold below still controls release.
                if self.goal_brake_future is None:
                    if not self.goal_brake_client.service_is_ready():
                        raise RuntimeError('Goal brake hold service unavailable')
                    self.goal_brake_future = self.goal_brake_client.call_async(Trigger.Request())
                    self.get_logger().info(
                        f'Goal brake hold requested: speed={self.odom.twist.twist.linear.x:.9f} '
                        f'm/s, sample={self.goal_sample_ros:.9f}; Road ownership retained')
                if not self.goal_brake_future.done():
                    return
                response = self.goal_brake_future.result()
                if not response.success:
                    raise RuntimeError('Goal brake hold rejected: ' + response.message)
            if (goal_fresh
                    and self.goal_sample_ros-self.goal_since >= thresholds['hold_s']):
                p = self.odom.pose.pose
                target = self.completion_target
                self.get_logger().info(
                    f'Goal held: target={target}, '
                    f'position={math.hypot(p.position.x-target["x"], p.position.y-target["y"]):.6f} m, '
                    f'yaw={math.degrees(abs(wrap_angle(quaternion_to_yaw(p.orientation)-target["yaw"]))):.6f} deg, '
                    f'speed={abs(self.odom.twist.twist.linear.x):.6f} m/s, '
                    f'hold={self.goal_sample_ros-self.goal_since:.3f} s')
                self.finish(True, 'goal_reached')
            return
        if self.state == 'LOGGER_FINISH':
            self.command_engage(False)
            if self.acknowledged('finish'):
                self.last_csv = self.logger_ack['csv']
                if self.logger_ack.get('status') == 'failed':
                    self.result.update(status='failed', reason=self.logger_ack['reason'])
                self.get_logger().info(f'Result: {self.result}; CSV: {self.logger_ack["csv"]}')
                self.stopped_since = None
                self.transition('CLEANUP_STOP')

    def abort_cleanup(self, reason):
        self.get_logger().error(f'Batch stopped: {reason}')
        self.command_engage(False)
        if self.last_csv:
            self.save_cleanup(False, reason)
        self.failures += 1
        self.done = True
        self.transition('DONE')

    def complete_run(self):
        self.save_cleanup(True, '')
        self.completed += 1
        self.failures += int(self.result['status'] != 'success')
        self.log_event = self.logger_ack = None
        if self.mode == 'rviz':
            self.transition('WAIT_GOAL')
        elif self.completed < self.config['runs']:
            self.transition('IDLE')
        else:
            self.done = True
            self.transition('DONE')
            self.get_logger().info(f'Batch complete: runs={self.completed}, failures={self.failures}')

    def save_cleanup(self, success, reason):
        # LOGGER_FINISH was acknowledged: the logger has already closed this
        # file. Record cleanup separately so a reached goal with failed cleanup
        # cannot be mistaken for a completed experiment by the CLI.
        if self.last_csv:
            path = Path(self.last_csv).with_suffix('.json')
            metadata = json.loads(path.read_text())
            metadata['cleanup_success'] = success
            if not success:
                metadata.update(status='failed', reason=f'cleanup_failed:{reason}')
            write_json(path, metadata)


def main(args=None):
    # Keep DDS alive long enough to publish disengage and finalize the CSV on
    # SIGINT/SIGTERM (the default rclpy handler shuts the context down first).
    rclpy.init(args=args, signal_handler_options=SignalHandlerOptions.NO)
    def stop(signum, frame):
        raise KeyboardInterrupt
    signal.signal(signal.SIGINT, stop)
    signal.signal(signal.SIGTERM, stop)
    node = BaselineManager()
    try:
        while rclpy.ok() and not (node.done and node.config['exit_when_done']):
            rclpy.spin_once(node, timeout_sec=0.1)
    except KeyboardInterrupt:
        if rclpy.ok():
            node.timer.cancel()
            node.finish(False, 'interrupted')
            deadline = time.monotonic() + 1.0
            while rclpy.ok() and time.monotonic() < deadline:
                node.command_engage(False)
                rclpy.spin_once(node, timeout_sec=0.1)
    finally:
        if rclpy.ok():
            node.command_engage(False)
            try:
                deadline = time.monotonic() + 2.0
                while not node.steering_reset_mode(False) and time.monotonic() < deadline:
                    rclpy.spin_once(node, timeout_sec=0.1)
            except Exception as exc:
                node.get_logger().error(f'Unable to release steering reset: {exc}')
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    if node.failures:
        raise SystemExit(1)


if __name__ == '__main__':
    main()
