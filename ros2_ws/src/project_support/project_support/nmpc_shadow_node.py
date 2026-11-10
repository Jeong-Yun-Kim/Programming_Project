"""Road-only NMPC observer. All application publications live under /project/nmpc."""

from dataclasses import asdict
import json
import math
from pathlib import Path
import signal
import time

from autoware_control_msgs.msg import Control
from autoware_planning_msgs.msg import Trajectory
from autoware_vehicle_msgs.msg import SteeringReport
from geometry_msgs.msg import AccelWithCovarianceStamped, PoseStamped
from nav_msgs.msg import Odometry, Path as PathMessage
import numpy as np
import rclpy
from rclpy.clock import Clock, ClockType
from rclpy.executors import ExternalShutdownException, SingleThreadedExecutor
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rclpy.signals import SignalHandlerOptions
from std_msgs.msg import String

from .demo_hud_data import yaw_of
from .nmpc.config import load_config
from .nmpc.evidence import EvidenceWriter, new_directory, source_hashes
from .nmpc.shadow import input_gate, RoadReferenceTracker
from .nmpc.solver import KinematicNMPC


class NMPCShadowNode(Node):
    """No CARLA client, command publishers, service clients or ownership mutation."""

    def __init__(self):
        super().__init__(
            'nmpc_shadow_node',
            enable_rosout=False,
            start_parameter_services=False,
            parameter_overrides=[Parameter('use_sim_time', value=True)],
        )
        self.declare_parameter('project_root', str(Path.home() / 'Programming_Project'))
        self.root = Path(self.get_parameter('project_root').value).expanduser().resolve()
        self.declare_parameter('config_file', str(self.root / 'configs/nmpc_shadow.yaml'))
        self.declare_parameter('output_root', str(self.root / 'results/nmpc_shadow/live'))
        config_path = Path(self.get_parameter('config_file').value)
        vehicle_path = self.root / 'configs/carla.yaml'
        self.config, self.weights, self.settings = load_config(config_path, vehicle_path)
        self.solver = KinematicNMPC(self.config, self.weights)
        self.tracker = RoadReferenceTracker()
        self.inputs = {}
        self.phase, self.handoff_latched = 'WAIT_START', False
        self.last_tick = self.last_sim_solve = self.last_state = self.last_result = None
        self.active_cycle = False
        self.status_pub = self.create_publisher(String, '/project/nmpc/shadow/status', 10)
        self.path_pub = self.create_publisher(
            PathMessage, '/project/nmpc/shadow/predicted_path', 1
        )
        live = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
        event = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(Odometry, '/localization/kinematic_state', self.on_state, live)
        self.create_subscription(Trajectory, '/planning/trajectory', self.on_reference, live)
        self.create_subscription(
            AccelWithCovarianceStamped, '/localization/acceleration', self.on_acceleration, live
        )
        self.create_subscription(
            SteeringReport, '/vehicle/status/steering_status', self.on_steering, live
        )
        self.create_subscription(Control, '/control/command/control_cmd', self.on_stock, live)
        self.create_subscription(String, '/parking/status', self.on_phase, event)
        self.directory = new_directory(self.get_parameter('output_root').value)
        sources = [config_path, vehicle_path, Path(__file__)]
        sources += sorted((Path(__file__).parent / 'nmpc').glob('*.py'))
        sources += [
            Path(__file__).parent / p for p in ('reference_trajectory.py', 'reference_adapters.py')
        ]
        import casadi

        self.evidence = EvidenceWriter(
            self.directory,
            {
                'mode': 'shadow',
                'solver': 'IPOPT',
                'casadi': casadi.__version__,
                'config': asdict(self.config),
                'weights': asdict(self.weights),
                'shadow': self.settings,
                'source_sha256': source_hashes(sources),
                'reference_point': 'carla_actor_origin',
                'vehicle_model': 'kinematic actor-origin approximation',
                'actual_control_publications': 0,
                'weight_status': 'Initial engineering weights; Not yet tuned',
            },
        )
        self.steady_clock = Clock(clock_type=ClockType.STEADY_TIME)
        self.timer = self.create_timer(
            self.settings['period_s'], self.cycle, clock=self.steady_clock
        )
        print('NMPC SHADOW READY ' + str(self.directory), flush=True)

    def receive(self, key, stamp, value, invalid=False):
        self.inputs[key] = {
            'stamp': stamp.sec + stamp.nanosec * 1e-9,
            'receipt': time.monotonic(),
            'value': value,
            'invalid': invalid,
        }

    def on_state(self, msg):
        p, q = msg.pose.pose.position, msg.pose.pose.orientation
        state = np.array((p.x, p.y, yaw_of(q), msg.twist.twist.linear.x))
        invalid = (
            msg.header.frame_id != 'map'
            or not np.isfinite(state).all()
            or not all(math.isfinite(v) for v in (q.x, q.y, q.z, q.w))
            or abs(q.x**2 + q.y**2 + q.z**2 + q.w**2 - 1) > 1e-3
        )
        if np.isnan(state).any():
            invalid = 'NAN_INPUT'
        elif np.isinf(state).any():
            invalid = 'INF_INPUT'
        self.receive('state', msg.header.stamp, state, invalid)

    def on_reference(self, msg):
        invalid = msg.header.frame_id != 'map' or not msg.points
        for p in msg.points:
            q = p.pose.orientation
            values = (
                p.pose.position.x,
                p.pose.position.y,
                q.x,
                q.y,
                q.z,
                q.w,
                p.longitudinal_velocity_mps,
            )
            if any(math.isnan(v) for v in values):
                invalid = 'NAN_INPUT'
                break
            if any(math.isinf(v) for v in values):
                invalid = 'INF_INPUT'
                break
        self.receive('reference', msg.header.stamp, msg, invalid)

    def on_acceleration(self, msg):
        self.receive('acceleration', msg.header.stamp, float(msg.accel.accel.linear.x))

    def on_steering(self, msg):
        self.receive('steering', msg.stamp, float(msg.steering_tire_angle))

    def on_stock(self, msg):
        self.receive(
            'stock',
            msg.stamp,
            (float(msg.longitudinal.acceleration), float(msg.lateral.steering_tire_angle)),
        )

    def on_phase(self, msg):
        self.phase = msg.data
        if msg.data in ('WAIT_STOP', 'PARKING', 'PARKED', 'PARKING_FAILED'):
            self.handoff_latched = True
        # A new process is required for another mission: an old latched road
        # event can never reactivate a node after it has observed handoff.
        if self.phase != 'ROAD_DRIVING' or self.handoff_latched:
            self.solver.reset('ROAD_INACTIVE')
            self.tracker.reset()
            self.clear_path()

    def fresh_input(self, key, now, wall):
        value = self.inputs.get(key)
        if (
            value is not None
            and not value['invalid']
            and 0 <= wall - value['receipt'] <= self.settings['input_max_age_s']
            and -self.settings['future_tolerance_s']
            <= now - value['stamp']
            <= self.settings['input_max_age_s']
            and np.isfinite(value['value']).all()
        ):
            return value['value']
        return None

    def clear_path(self):
        path = PathMessage()
        path.header.frame_id = 'map'
        path.header.stamp = self.get_clock().now().to_msg()
        self.path_pub.publish(path)

    def cycle(self):
        # SingleThreadedExecutor plus this guard forbids overlapping solver calls.
        if self.active_cycle:
            return
        self.active_cycle = True
        start, cpu = time.monotonic(), time.process_time()
        now = self.get_clock().now().nanoseconds * 1e-9
        period = None if self.last_tick is None else start - self.last_tick
        self.last_tick = start
        row = {
            'mode': 'shadow',
            'phase': self.phase,
            'sim_time': now,
            'wall_time': time.time(),
            'monotonic_time': start,
            'alarms': [],
            'solve_attempted': False,
            'period_ms': period * 1000 if period is not None else None,
            'missed_cycles': max(
                0, math.floor((period or 0) / self.settings['period_s'] + 0.05) - 1
            ),
        }
        try:
            self.evaluate(row, now, start)
        except (ValueError, TypeError, AttributeError, IndexError) as error:
            row.update(status='INVALID_REFERENCE', detail=str(error))
            self.solver.reset('INVALID_REFERENCE')
            self.tracker.reset()
        finally:
            row['cycle_time_ms'] = (time.monotonic() - start) * 1000
            row['process_cpu_ms'] = (time.process_time() - cpu) * 1000
            row['period_overrun'] = row['cycle_time_ms'] > self.settings['period_s'] * 1000 or (
                period is not None and period > self.settings['period_s'] * 1.1
            )
            if row['period_overrun']:
                row['alarms'].append('PERIOD_OVERRUN')
            if row.get('solve_time_ms', 0) > 100:
                row['alarms'].append('SOLVE_GT_100_MS')
            if row['status'] not in (
                'SUCCESS',
                'NMPC_SHADOW_ROAD_INACTIVE',
                'CLOCK_PAUSED',
                'WAITING_FOR_STATE',
                'WAITING_FOR_REFERENCE',
            ):
                row['alarms'].append(row['status'])
            if not row.get('success'):
                self.clear_path()
            # Strict JSON: never serialize NaN/Inf as if they were observations.
            row = {
                k: (None if isinstance(v, float) and not math.isfinite(v) else v)
                for k, v in row.items()
            }
            self.evidence.write(row)
            self.status_pub.publish(String(data=json.dumps(row, allow_nan=False)))
            self.active_cycle = False

    def evaluate(self, row, now, wall):
        state_info, ref_info = self.inputs.get('state'), self.inputs.get('reference')
        for name, value in (('state', state_info), ('reference', ref_info)):
            if value is not None:
                row[name + '_header_age_s'] = now - value['stamp']
                row[name + '_receipt_age_s'] = wall - value['receipt']
        gate = input_gate(
            'INACTIVE' if self.handoff_latched else self.phase,
            state_info,
            ref_info,
            now,
            wall,
            self.settings,
        )
        if gate:
            row['status'] = gate
            self.solver.reset(gate)
            self.tracker.reset()
            return
        state = state_info['value']
        row.update(zip(('x', 'y', 'yaw', 'v'), (float(v) for v in state)))
        if self.last_sim_solve is not None:
            gap = now - self.last_sim_solve
            if gap < 0 or gap > self.config.time_discontinuity_s:
                self.solver.reset('TIME_DISCONTINUITY')
                self.tracker.reset()
            elif gap < 1e-6:
                row['status'] = 'CLOCK_PAUSED'
                return
        if (
            self.last_state is not None
            and np.linalg.norm(state[:2] - self.last_state[:2]) > self.config.localization_jump_m
        ):
            self.solver.reset('LOCALIZATION_JUMP')
            self.tracker.reset()
        horizon = self.tracker.horizon(ref_info['value'], state, self.config)
        acceleration = self.fresh_input('acceleration', now, wall)
        steering = self.fresh_input('steering', now, wall)
        stock = self.fresh_input('stock', now, wall)
        row.update(
            a_measured=acceleration,
            delta_measured=steering,
            a_stock=stock[0] if stock is not None else None,
            delta_stock=stock[1] if stock is not None else None,
            previous_input_source=(
                'acceleration:measured'
                if acceleration is not None
                else 'acceleration:zero_initialization'
            )
            + ','
            + ('steering:measured' if steering is not None else 'steering:zero_initialization'),
        )
        for key in ('acceleration', 'steering', 'stock'):
            value = self.inputs.get(key)
            if value is not None and not np.isfinite(value['value']).all():
                row['alarms'].append('NONFINITE_' + key.upper())
        previous = (
            acceleration if acceleration is not None else 0.0,
            steering if steering is not None else 0.0,
        )
        result = self.solver.solve(state, horizon, previous, timestamp=now)
        self.last_sim_solve, self.last_state = now, state.copy()
        p = horizon.points[0]
        row.update(
            status=result.status,
            success=result.success,
            backend_status=result.backend_status,
            solve_attempted=True,
            solve_time_ms=result.solve_time_ms,
            iterations=result.iterations,
            objective=result.objective_value,
            constraint_violation=result.max_constraint_violation,
            nmpc_a=result.first_acceleration,
            nmpc_delta=result.first_steering,
            trajectory_id=horizon.trajectory_id,
            segment_id=horizon.segment_id,
            reference_x=p.x,
            reference_y=p.y,
            reference_yaw=p.yaw,
            reference_v=p.v_ref,
            reference_curvature=p.curvature,
            warm_start_used=result.warm_start_used,
            warm_start_reset_reason=result.warm_start_reset_reason,
        )
        if result.initial_errors:
            row.update(
                e_y=result.initial_errors.lateral,
                e_psi=result.initial_errors.yaw,
                e_v=result.initial_errors.velocity,
            )
        if result.success:
            if self.last_result is not None:
                if (
                    abs(result.first_acceleration - self.last_result.first_acceleration)
                    > self.settings['acceleration_jump_alarm']
                ):
                    row['alarms'].append('LARGE_ACCELERATION_JUMP')
                if (
                    abs(result.first_steering - self.last_result.first_steering)
                    > self.settings['steering_jump_alarm']
                ):
                    row['alarms'].append('LARGE_STEERING_JUMP')
            self.last_result = result
            path = PathMessage()
            path.header.frame_id = 'map'
            path.header.stamp = self.get_clock().now().to_msg()
            for x, y, yaw, _ in result.predicted_states:
                pose = PoseStamped()
                pose.header = path.header
                pose.pose.position.x, pose.pose.position.y = float(x), float(y)
                pose.pose.orientation.z, pose.pose.orientation.w = (
                    math.sin(yaw / 2),
                    math.cos(yaw / 2),
                )
                path.poses.append(pose)
            self.path_pub.publish(path)
        else:
            self.last_result = None


def main(args=None):
    rclpy.init(args=args, signal_handler_options=SignalHandlerOptions.NO)
    stopped = False

    def stop(signum, frame):
        nonlocal stopped
        stopped = True

    signal.signal(signal.SIGINT, stop)
    signal.signal(signal.SIGTERM, stop)
    node = None
    executor = SingleThreadedExecutor()
    try:
        node = NMPCShadowNode()
        executor.add_node(node)
        while rclpy.ok() and not stopped:
            executor.spin_once(timeout_sec=0.1)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if node is not None:
            node.evidence.close()
            executor.remove_node(node)
            node.destroy_node()
        executor.shutdown()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
