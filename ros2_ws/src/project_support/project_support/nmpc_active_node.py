"""Road-only active NMPC adapter; the existing gate/interface remains the writer."""

import csv
from dataclasses import asdict
import json
import math
from pathlib import Path
import time

from autoware_control_msgs.msg import Control
from autoware_planning_msgs.msg import Trajectory
from autoware_vehicle_msgs.msg import Engage, SteeringReport
from geometry_msgs.msg import AccelWithCovarianceStamped
from nav_msgs.msg import Odometry
import numpy as np
from rclpy.clock import Clock, ClockType
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import String
from std_srvs.srv import Trigger
from tier4_vehicle_msgs.msg import ActuationCommandStamped
import yaml

from .demo_hud_data import yaw_of
from .nmpc.config import load_config
from .nmpc.context_runtime import ContextRuntime
from .nmpc.evidence import FIELDS, source_hashes, statistics
from .nmpc.road_control import (
    AUTO_TOPIC, HEARTBEAT_TOPIC, NMPC_TOPIC, command_from_solution, populate_control, road_authorized,
    RoadStopHold,
)
from .nmpc.shadow import input_gate, RoadReferenceTracker
from .nmpc.solver import KinematicNMPC


class NMPCActiveNode(Node):
    """One serialized 10 Hz solve. No CARLA control, gear, route or normal engage writes."""

    def __init__(self, root, directory, *, mode='nmpc_active', weight_mode='fixed',
                 adaptive_shadow=False):
        super().__init__('nmpc_road_controller', enable_rosout=False,
                         parameter_overrides=[Parameter('use_sim_time', value=True)])
        self.root, self.directory, self.mode = Path(root), Path(directory), mode
        self.config, self.weights, self.settings = load_config(
            self.root / 'configs/nmpc_shadow.yaml', self.root / 'configs/carla.yaml')
        self.solver = KinematicNMPC(self.config, self.weights)
        self.context_runtime = ContextRuntime(self.root, self.directory, self.solver,
                                              weight_mode, adaptive_shadow)
        self.tracker = RoadReferenceTracker()
        self.stop_hold = RoadStopHold()
        self.inputs = {}
        self.phase = 'WAIT_START'
        self.engaged = self.acquired = self.released = self.started = False
        self.engage_receipt = -math.inf
        self.failure = self.planned_stop = None
        self.last_tick = self.last_solve = None
        self.command_pub = None
        self.ownership = None
        self.rows = []
        self.safety = {}
        self.owner_status = {}
        self.stop_client = self.create_client(Trigger, '/vehicle_cmd_gate/service/external_emergency_stop')
        self.clear_client = self.create_client(Trigger, '/vehicle_cmd_gate/service/clear_external_emergency_stop')
        self.clear_future = None
        self.status_pub = self.create_publisher(String, '/project/nmpc/active/status', 10)
        self.context_pub = self.create_publisher(String, '/project/nmpc/context', 10)
        live = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
        event = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(Odometry, '/localization/kinematic_state', self.on_state, live)
        self.create_subscription(Trajectory, '/planning/trajectory', self.on_reference, live)
        self.create_subscription(Control, '/control/command/control_cmd', self.on_applied, live)
        self.create_subscription(Control, '/project/nmpc/stock/control_cmd', self.on_stock, live)
        self.create_subscription(SteeringReport, '/vehicle/status/steering_status',
            lambda m:self.receive('steering', m.stamp, float(m.steering_tire_angle)), live)
        self.create_subscription(AccelWithCovarianceStamped, '/localization/acceleration',
            lambda m:self.receive('acceleration', m.header.stamp, float(m.accel.accel.linear.x)), live)
        self.create_subscription(ActuationCommandStamped, '/control/command/actuation_cmd',
                                 self.on_actuation, live)
        self.create_subscription(String, '/parking/status', self.on_phase, event)
        self.create_subscription(Engage, '/api/autoware/get/engage', self.on_engage, event)
        self.create_subscription(String, '/project/nmpc/road_owner/status',
                                 lambda m: setattr(self, 'owner_status', json.loads(m.data)), event)
        self.fields = list(FIELDS) + [
            'controller_mode', 'controller_owner', 'published', 'applied_a', 'applied_delta',
            'applied_stamp', 'applied_receipt_age_s', 'command_velocity', 'command_jerk',
            'command_steering_rate', 'engaged', 'parking_phase', 'signal_phase',
            'distance_to_stop_line', 'route_s', 'route_cte', 'stock_publisher_count',
            'nmpc_publisher_count', 'failure',
            'max_corner_offset',
            'actuation_steer', 'actuation_throttle', 'actuation_brake',
            'router_owner', 'router_stock_forwarded', 'router_nmpc_forwarded',
            'stock_observer_publisher_count', 'auto_input_publisher_count',
            'command_acceleration', 'stop_hold', 'stop_hold_event',
        ]
        self.files = [(self.directory / n).open('x', newline='') for n in ('control.csv', 'solver.csv')]
        self.writers = [csv.DictWriter(f, self.fields, extrasaction='ignore') for f in self.files]
        for w in self.writers:
            w.writeheader()
        sources = list((Path(__file__).parent / 'nmpc').glob('*.py')) + [Path(__file__)]
        sources += [Path(__file__).parent / 'nmpc_road_gate.py',
                    self.root / 'scripts/run_nmpc_active.py', self.root / 'scripts/main_full_mission.py',
                    self.root / 'configs/nmpc_shadow.yaml', self.root / 'configs/carla.yaml']
        sources += [self.root / 'configs/nmpc_actuator.yaml', self.root / 'configs/nmpc_steering_map.csv']
        sources += [self.root / 'configs/context_adaptive_nmpc.yaml']
        self.metadata = dict(mode=mode, weights=asdict(self.weights), config=asdict(self.config),
                             source_sha256=source_hashes(sources))
        (self.directory / 'metadata.yaml').write_text(yaml.safe_dump(self.metadata))
        for source in sources:
            target = self.directory / 'source' / source.relative_to(self.root)
            target.parent.mkdir(parents=True, exist_ok=True)
            target.write_bytes(source.read_bytes())
        self.timer = self.create_timer(.1, self.cycle, clock=Clock(clock_type=ClockType.STEADY_TIME))

    def receive(self, key, stamp, value, invalid=False):
        self.inputs[key] = dict(stamp=stamp.sec + stamp.nanosec * 1e-9,
                                receipt=time.monotonic(), value=value, invalid=invalid)

    def on_state(self, msg):
        p, q = msg.pose.pose.position, msg.pose.pose.orientation
        state = np.array([p.x, p.y, yaw_of(q), msg.twist.twist.linear.x])
        invalid = (msg.header.frame_id != 'map' or not np.isfinite(state).all()
                   or not np.isfinite([q.x, q.y, q.z, q.w]).all()
                   or abs(q.x*q.x + q.y*q.y + q.z*q.z + q.w*q.w - 1) > 1e-3)
        self.receive('state', msg.header.stamp, state, invalid)

    def on_reference(self, msg):
        invalid = msg.header.frame_id != 'map' or not msg.points
        self.receive('reference', msg.header.stamp, msg, invalid)

    def on_applied(self, msg):
        self.receive('applied', msg.stamp,
                     [msg.longitudinal.acceleration, msg.lateral.steering_tire_angle])

    def on_stock(self, msg):
        self.receive('stock', msg.stamp,
                     [msg.longitudinal.acceleration, msg.lateral.steering_tire_angle])

    def on_actuation(self, msg):
        values = [msg.actuation.steer_cmd, msg.actuation.accel_cmd, msg.actuation.brake_cmd]
        self.receive('actuation', msg.header.stamp, values)
        if self.started and not self.released and (not np.isfinite(values).all() or abs(values[0]) >= .99999):
            self.stop('ACTUATOR_SATURATION_OR_NONFINITE')

    def on_engage(self, msg):
        was = self.engaged
        self.engaged, self.engage_receipt = msg.engage, time.monotonic()
        if was and not self.engaged and self.started and not self.released:
            self.release('MANAGER_DISENGAGED')

    def on_phase(self, msg):
        self.phase = msg.data
        if self.acquired and msg.data in ('WAIT_STOP', 'PARKING', 'PARKED', 'PARKING_FAILED'):
            self.release('PARKING_PHASE_' + msg.data)
            if self.ownership:
                self.ownership.event('PARKING_PHASE', phase=msg.data)

    def acquire(self, ownership):
        if self.mode != 'nmpc_active':
            raise RuntimeError('Only explicit active mode may acquire')
        if self.count_publishers(NMPC_TOPIC):
            raise RuntimeError('NMPC proposal path not isolated')
        self.ownership = ownership
        ownership.select(True)
        self.command_pub = self.create_publisher(Control, NMPC_TOPIC, 1)
        self.acquired = True
        ownership.event('ACQUIRED')

    def stop(self, reason, *, planned=False):
        if self.failure or self.planned_stop:
            return
        if planned:
            self.planned_stop = reason
        else:
            self.failure = reason
        # A lost request is still protected by the independent .3 s gate timeout.
        self.stop_client.call_async(Trigger.Request())
        self.solver.reset(reason)
        if self.ownership:
            self.ownership.event('PLANNED_STOP' if planned else 'ABORT', reason=reason)
        print('NMPC ' + ('PLANNED STOP ' if planned else 'ABORT ') + reason, flush=True)

    def release(self, reason):
        if self.released:
            return
        self.released = True
        self.stop_client.call_async(Trigger.Request())
        if self.command_pub:
            self.destroy_publisher(self.command_pub)
            self.command_pub = None
        if self.ownership:
            self.ownership.event('RELEASED', reason=reason)

    def graph_ok(self):
        expected = {AUTO_TOPIC: '/nmpc_road_gate', HEARTBEAT_TOPIC: '/nmpc_road_gate',
                    NMPC_TOPIC: '/nmpc_road_controller',
                    '/control/command/control_cmd': '/vehicle_cmd_gate',
                    '/control/command/actuation_cmd': '/autoware_raw_vehicle_cmd_converter'}
        for topic, owner in expected.items():
            actual = [p.node_namespace.rstrip('/') + '/' + p.node_name
                      for p in self.get_publishers_info_by_topic(topic)]
            if actual != [owner]:
                return False
        return True

    def cycle(self):
        wall, cpu = time.monotonic(), time.process_time()
        now = self.get_clock().now().nanoseconds * 1e-9
        owner = 'NONE'
        if self.phase in ('PARKING', 'PARKED'):
            owner = 'ParkingFollower'
        elif self.failure or self.planned_stop or self.released:
            owner = 'VEHICLE_GATE_STOP'
        elif self.started:
            owner = 'NMPC'
        row = dict(sim_time=now, wall_time=time.time(), monotonic_time=wall, mode=self.mode,
                   controller_mode=self.mode, controller_owner=owner,
                   phase=self.phase, parking_phase=self.phase, engaged=self.engaged,
                   status='INACTIVE', published=False, alarms=[], **self.safety)
        row.update(router_owner=self.owner_status.get('owner'),
                   router_stock_forwarded=self.owner_status.get('forwarded', {}).get('Stock'),
                   router_nmpc_forwarded=self.owner_status.get('forwarded', {}).get('NMPC'))
        if self.last_tick is not None:
            row['period_ms'] = (wall - self.last_tick) * 1000
        self.last_tick = wall
        try:
            self.run_cycle(row, now, wall)
        except Exception as exc:
            row.update(status='INVALID_REFERENCE', detail=str(exc))
            self.solver.reset('INVALID_REFERENCE')
            self.tracker.reset()
            self.stop_hold.reset()
            if self.engaged and self.acquired and not self.released:
                self.stop(type(exc).__name__ + ': ' + str(exc))
        row.update(cycle_time_ms=(time.monotonic() - wall) * 1000,
                   process_cpu_ms=(time.process_time() - cpu) * 1000,
                   failure=self.failure)
        row['period_overrun'] = row['cycle_time_ms'] > 100
        row['missed_cycles'] = (max(0, int(row.get('period_ms', 0) // 100) - 1)
                                if row.get('period_ms', 0) > 150 else 0)
        if row['period_overrun']:
            row['alarms'].append('PERIOD_OVERRUN')
        if row.get('solve_time_ms', 0) > 100:
            row['alarms'].append('SOLVE_OVER_100_MS')
        self.rows.append(row)
        out = dict(row, alarms=json.dumps(row['alarms']))
        for w, f in zip(self.writers, self.files):
            w.writerow(out)
            f.flush()
        diagnostic = {k: (None if isinstance(v, float) and not math.isfinite(v) else v)
                      for k, v in out.items()}
        self.status_pub.publish(String(data=json.dumps(diagnostic, allow_nan=False)))

    def run_cycle(self, row, now, wall):
        state, reference = self.inputs.get('state'), self.inputs.get('reference')
        if state:
            row.update(zip(('x', 'y', 'yaw', 'v'), map(float, state['value'])))
        applied = self.inputs.get('applied')
        if applied:
            row.update(applied_a=applied['value'][0], applied_delta=applied['value'][1],
                       applied_stamp=applied['stamp'], applied_receipt_age_s=wall-applied['receipt'])
        for key, field in [('steering', 'delta_measured'), ('acceleration', 'a_measured')]:
            measured = self.inputs.get(key)
            if measured and wall-measured['receipt'] < .5 and math.isfinite(measured['value']):
                row[field] = measured['value']
        actuation = self.inputs.get('actuation')
        if actuation and wall-actuation['receipt'] < .5:
            row.update(zip(('actuation_steer', 'actuation_throttle', 'actuation_brake'), actuation['value']))
        for key in ('state', 'reference'):
            info = self.inputs.get(key)
            if info:
                row[key + '_header_age_s'] = now - info['stamp']
                row[key + '_receipt_age_s'] = wall - info['receipt']
        if self.failure or self.planned_stop or self.released:
            row['status'] = 'STOPPING' if not self.released else 'NMPC_ROAD_RELEASED'
            return
        if self.mode == 'nmpc_active' and not self.acquired:
            row['status'] = 'WAITING_FOR_OWNER'
            return
        if self.clear_future and self.clear_future.done() and not self.clear_future.result().success:
            raise ValueError('GATE_STOP_CLEAR_REJECTED')
        if self.acquired and not self.engaged:
            # The independent router owns stopped-state heartbeat renewal.
            row['status'] = 'WAITING_FOR_MANAGER_ENGAGE'
            return
        gate = input_gate(self.phase, state, reference, now, wall, self.settings)
        if gate:
            row['status'] = gate
            self.solver.reset(gate)
            self.tracker.reset()
            self.stop_hold.reset()
            if self.engaged and self.acquired:
                self.stop(gate)
            return
        if self.acquired and not self.graph_ok():
            self.ownership.report['conflict_count'] += 1
            self.stop('OWNERSHIP_CONFLICT')
            row['status'] = 'OWNERSHIP_CONFLICT'
            return
        if self.acquired and (self.owner_status.get('owner') != 'NMPC' or self.owner_status.get('failed')):
            raise ValueError('ROAD_OWNER_NOT_READY: ' + str(self.owner_status))
        if self.acquired and wall - self.engage_receipt > .5:
            raise ValueError('STALE_ENGAGEMENT')
        actual = state['value']
        if actual[3] < -.1:
            raise ValueError('UNEXPECTED_ROAD_REVERSE')
        if self.last_solve and now - self.last_solve > self.config.time_discontinuity_s:
            raise ValueError('CONTROL_TIME_DISCONTINUITY')
        horizon = self.tracker.horizon(reference['value'], actual, self.config)
        applied = self.inputs.get('applied')
        if not applied or wall - applied['receipt'] > .3 or not np.isfinite(applied['value']).all():
            raise ValueError('STALE_APPLIED_COMMAND')
        previous = applied['value']
        row.update(applied_a=previous[0], applied_delta=previous[1], applied_stamp=applied['stamp'],
                   applied_receipt_age_s=wall - applied['receipt'],
                   previous_input_source='final_gate_control_feedback')
        stock = self.inputs.get('stock')
        if stock and wall - stock['receipt'] < .3:
            row.update(a_stock=stock['value'][0], delta_stock=stock['value'][1])
        policy = self.context_runtime.prepare(self.tracker.reference, self.tracker.projection,
                                              horizon, now)
        result = self.solver.solve(actual, horizon, previous, timestamp=now, **policy)
        self.context_runtime.record(actual, actual, horizon, previous, result, now, 'ROAD',
                                    signal_phase=self.safety.get('signal_phase', ''),
                                    route_s=self.safety.get('route_s', ''))
        self.context_pub.publish(String(data=json.dumps(self.context_runtime.diagnostic,
                                                        allow_nan=False)))
        self.last_solve = now
        p = horizon.points[0]
        row.update(status=result.status, success=result.success, backend_status=result.backend_status,
                   solve_attempted=True, solve_time_ms=result.solve_time_ms, iterations=result.iterations,
                   objective=result.objective_value, constraint_violation=result.max_constraint_violation,
                   nmpc_a=result.first_acceleration, nmpc_delta=result.first_steering,
                   trajectory_id=horizon.trajectory_id, segment_id=horizon.segment_id,
                   reference_x=p.x, reference_y=p.y, reference_yaw=p.yaw, reference_v=p.v_ref,
                   reference_curvature=p.curvature, warm_start_used=result.warm_start_used,
                   warm_start_reset_reason=result.warm_start_reset_reason)
        if result.initial_errors:
            row.update(e_y=result.initial_errors.lateral, e_psi=result.initial_errors.yaw,
                       e_v=result.initial_errors.velocity)
        if not result.success:
            raise ValueError('SOLVER_' + result.status)
        # Also check actual bounding-box corners against the surveyed corridor
        # in the runner, including yaw and the measured CARLA vehicle dimensions.
        if abs(row['e_y']) > .6 or abs(row['e_psi']) > .25:
            raise ValueError('TRACKING_CORRIDOR')
        # Prior failed run showed growing yaw oscillation on a fast straight;
        # abort while braking still has corridor margin, before footprint loss.
        if actual[3] > 7 and abs(p.curvature) < .01 and abs(row['e_psi']) > .05:
            raise ValueError('FAST_STRAIGHT_YAW_DIVERGENCE')
        command = command_from_solution(
            result, self.config, previous, solved_at=wall, now=time.monotonic(),
            solution_trajectory_id=horizon.trajectory_id, trajectory_id=self.tracker.reference.trajectory_id,
            reference_velocity=float(horizon.states[1, 3]))
        # Recheck input receipt ages after optimization, before any publication.
        gate = input_gate(self.phase, state, reference, now, time.monotonic(), self.settings)
        if gate:
            raise ValueError(gate)
        if self.mode == 'nmpc_active':
            # Validated solution first; the hold only replaces longitudinal output.
            command, event = self.stop_hold.apply(command, horizon, float(actual[3]),
                                                  self.config, previous)
            row.update(stop_hold=self.stop_hold.active, stop_hold_event=event)
        row.update(command_velocity=command.velocity, command_acceleration=command.acceleration,
                   command_jerk=command.jerk, command_steering_rate=command.steering_rate)
        if abs(command.jerk) > 5:
            row['alarms'].append('LARGE_ACCELERATION_JUMP')
        if road_authorized(self.mode, self.acquired, self.engaged, self.phase,
                           self.released, self.failure):
            if not self.started and abs(actual[3]) >= .05:
                raise ValueError('TAKEOVER_REQUIRES_STOP')
            self.command_pub.publish(populate_control(Control(), command, self.get_clock().now().to_msg()))
            row.update(published=True, controller_owner='NMPC', stock_publisher_count=0,
                       nmpc_publisher_count=1,
                       stock_observer_publisher_count=self.count_publishers('/project/nmpc/stock/control_cmd'),
                       auto_input_publisher_count=self.count_publishers(AUTO_TOPIC))
            if not self.started:
                # The gate has maintained its independent brake throughout setup.
                # Clear only after a valid solution and live heartbeat exist.
                self.clear_future = self.clear_client.call_async(Trigger.Request())
                self.started = True
                self.ownership.event('TAKEOVER', endpoints=self.ownership.endpoints())

    def close_evidence(self):
        try:
            self.context_runtime.close()
        except RuntimeError as error:
            self.failure = self.failure or str(error)
        for f in self.files:
            f.close()
        rows = [r for r in self.rows if r.get('published')]
        solves = [r for r in self.rows if r.get('solve_attempted')]
        def rms(key):
            v = [r[key] for r in rows if r.get(key) is not None]
            return float(np.sqrt(np.mean(np.square(v)))) if v else None
        errors = {k: dict(rmse=rms(k), max_abs=max((abs(r[k]) for r in rows), default=None))
                  for k in ('e_y', 'e_psi', 'e_v')}
        report = dict(mode=self.mode, failure=self.failure, planned_stop=self.planned_stop,
                      publications=len(rows), solves=len(solves), successes=sum(r['success'] for r in solves),
                      timing_ms=statistics([r['solve_time_ms'] for r in solves]), tracking=errors,
                      comfort={k: rms(k) for k in ('nmpc_a', 'nmpc_delta', 'command_jerk', 'command_steering_rate')},
                      max_jerk=max((abs(r['command_jerk']) for r in rows), default=None),
                      max_speed=max((r['v'] for r in rows), default=None),
                      travel_time=rows[-1]['sim_time']-rows[0]['sim_time'] if rows else None,
                      period_overruns=sum(r['period_overrun'] for r in rows),
                      missed_cycles=sum(r['missed_cycles'] for r in rows),
                      cycle_period_ms=statistics([r['period_ms'] for r in rows if 'period_ms' in r]),
                      cpu_ms=statistics([r['process_cpu_ms'] for r in rows]),
                      max_receipt_age=max((r['reference_receipt_age_s'] for r in rows), default=None),
                      max_header_age=max((r['reference_header_age_s'] for r in rows), default=None),
                      stop_hold=dict(
                          admissions=self.stop_hold.admissions, releases=self.stop_hold.releases,
                          held_publications=sum(bool(r.get('stop_hold')) for r in rows)),
                      metadata=self.metadata)
        (self.directory / 'summary.yaml').write_text(yaml.safe_dump(report, sort_keys=False))
        return report
