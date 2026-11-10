"""Observe the existing interface/Stock road run; never tick or drive CARLA."""
import csv
import json
import math
from pathlib import Path
import time

import rclpy
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import DurabilityPolicy, QoSProfile
from autoware_planning_msgs.msg import Trajectory
from autoware_vehicle_msgs.msg import Engage
from std_msgs.msg import String
import yaml

from project_support.demo_hud_data import tracking, yaw_of
from project_support.npc_scenario import actor_pose, ReferenceProjection
from project_support.reference_adapters import road_reference
from project_support.traffic_signal_mapping import project

ROOT = Path(__file__).resolve().parents[1]
FIXTURE = ROOT/'configs/generated/validation/candidate_0136_verified'
SMOOTHER = '/planning/scenario_planning/velocity_smoother'


class MainTelemetry(Node):
    def __init__(self, world, ego, folder, config):
        super().__init__('main_full_mission', parameter_overrides=[Parameter('use_sim_time', value=True)])
        self.world, self.ego, self.folder, self.config = world, ego, folder, config
        self.phase = 'WAIT_START'
        self.engaged = False
        self.gate_received = -math.inf
        self.current_limit = None
        self.trajectories, self.received = {}, {}
        self.rows, self.collisions, self.reference_errors = [], [], []
        self.reference_count = 0
        self.last_sample = self.last_inventory = self.last_reference = -math.inf
        self.last_print = time.monotonic()
        self.inventory_count = 0
        self.road_done = False
        candidate = yaml.safe_load((FIXTURE/'validation.yaml').read_text())['candidate']
        self.path = candidate['reference_path']
        self.goal = candidate['parking']['approach_pose']
        self.projection = ReferenceProjection(self.path)
        mapping = yaml.safe_load((ROOT/'configs/generated/traffic_signals/traffic_signal_mapping.yaml').read_text())
        from project_support.carla_traffic_light_bridge import discover
        self.lights = discover(world, mapping)
        self.stop_s = {s['opendrive_id']: project(s['carla_stop_pose'], self.path)['s_m'] for s in mapping['signals']}
        for name, topic in {
            'planning': '/planning/trajectory',
            'path_optimizer': '/planning/scenario_planning/lane_driving/motion_planning/path_optimizer/trajectory',
            'motion_velocity': '/planning/scenario_planning/lane_driving/motion_planning/motion_velocity_planner/trajectory',
            'smoother_input': '/planning/scenario_planning/scenario_selector/trajectory',
            'smoother_output': SMOOTHER+'/trajectory',
        }.items():
            self.create_subscription(Trajectory, topic, lambda m, k=name: self.receive(k, m), 1)
        qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(String, '/parking/status', self.parking_state, qos)
        self.create_subscription(Engage, '/api/autoware/get/engage', self.engage_state, qos)
        from autoware_internal_planning_msgs.msg import VelocityLimit
        self.create_subscription(VelocityLimit, '/planning/scenario_planning/current_max_velocity',
                                 lambda m: setattr(self, 'current_limit', float(m.max_velocity)), qos)
        self.disengage_pub = self.create_publisher(Engage, '/autoware/engage', 10)
        self.csv = (folder/'road_telemetry.csv').open('w', newline='')
        self.writer = None
        self.actor_file = (folder/'actor_inventory.jsonl').open('w')
        self.reference_file = (folder/'road_reference.jsonl').open('w')
        import carla
        self.sensor = world.spawn_actor(world.get_blueprint_library().find('sensor.other.collision'),
                                        carla.Transform(), attach_to=ego)
        self.sensor.listen(lambda e: self.collisions.append(dict(frame=e.frame, other_id=e.other_actor.id,
                                                                other_type=e.other_actor.type_id)))

    def receive(self, key, message):
        self.trajectories[key] = message
        self.received[key] = time.monotonic()

    def engage_state(self, message):
        self.engaged = message.engage
        self.gate_received = time.monotonic()

    def parking_state(self, message):
        self.phase = message.data
        if self.phase == 'ROAD_DRIVING':
            self.road_done = False
        if self.phase in ('PARKING', 'PARKED'):
            self.road_done = True

    def spin(self, seconds):
        deadline = time.monotonic()+seconds
        while time.monotonic() < deadline:
            rclpy.spin_once(self, timeout_sec=min(.05, max(0., deadline-time.monotonic())))

    def no_npc_nodes(self):
        names = self.get_node_names()
        forbidden = [n for n in names if 'npc_validation' in n or 'ground_truth_objects' in n]
        if forbidden:
            raise RuntimeError('NPC nodes must be OFF: '+str(forbidden))

    def preflight(self):
        from rcl_interfaces.srv import GetParameters
        self.no_npc_nodes()
        if self.engaged or time.monotonic()-self.gate_received > 2.:
            raise RuntimeError('Road controller must be disengaged before speed override')
        interfaces = [(n, ns) for n, ns in self.get_node_names_and_namespaces() if n == 'autoware_carla_interface']
        if len(interfaces) != 1:
            raise RuntimeError('Exactly one existing CARLA interface required')
        name, ns = interfaces[0]
        client = self.create_client(GetParameters, ns.rstrip('/')+'/'+name+'/get_parameters')
        try:
            if not client.wait_for_service(timeout_sec=10.):
                raise RuntimeError('CARLA interface parameter service unavailable')
            future = client.call_async(GetParameters.Request(names=['max_real_delta_seconds', 'fixed_delta_seconds']))
            deadline = time.monotonic()+10.
            while not future.done() and time.monotonic() < deadline:
                self.spin(.05)
            if not future.done():
                raise RuntimeError('CARLA timing readback timed out')
            values = [v.double_value for v in future.result().values]
            self.wall_step = values[0]
            if any(abs(v-.05) > 1e-9 for v in values):
                raise RuntimeError('Main stack requires physics/wall timing 0.05; got '+str(values))
        finally:
            self.destroy_client(client)

    def sample(self):
        from main_full_mission import check_inventory, inventory
        snap = self.world.get_snapshot()
        # CARLA elapsed_seconds includes pre-interface world time. The existing
        # interface publishes GameTime (accumulated deltas since its startup).
        # Compare ROS message stamps ONLY against that same ROS /clock domain.
        t = self.get_clock().now().nanoseconds*1e-9
        if self.collisions:
            raise RuntimeError('Collision observed by main mission sensor')
        if t-self.last_inventory >= 1.:
            self.last_inventory = t
            rows = inventory(self.world)
            self.actor_file.write(json.dumps(dict(simulation_time=t,
                carla_elapsed_seconds=snap.timestamp.elapsed_seconds, phase=self.phase, vehicles=rows))+'\n')
            self.actor_file.flush()
            self.inventory_count += 1
            check_inventory(rows, parking=self.road_done)
            self.no_npc_nodes()
        if self.road_done or t-self.last_sample < .19 or self.phase != 'ROAD_DRIVING':
            return
        self.last_sample = t
        message = self.trajectories.get('planning')
        if message is None or not message.points:
            if self.engaged and self.ego.get_velocity().length() > .3:
                raise RuntimeError('Moving ego has no planning trajectory')
            return
        p = actor_pose(self.ego)
        points = [dict(x=q.pose.position.x, y=q.pose.position.y, yaw=yaw_of(q.pose.orientation),
                       speed=float(q.longitudinal_velocity_mps)) for q in message.points]
        errors = tracking((p['x'], p['y'], p['yaw']), points)
        stamp = message.header.stamp.sec+message.header.stamp.nanosec*1e-9
        age = t-stamp
        speed = self.ego.get_velocity().length()
        if self.engaged and speed > .3 and (age > 2. or time.monotonic()-self.received['planning'] > 2.):
            raise RuntimeError('Planning trajectory stale during road movement')
        front = self.ego.bounding_box.get_world_vertices(self.ego.get_transform())
        front_s = float(max(self.projection.distances([[v.x, -v.y] for v in front])))
        hit = project(p, self.path)
        row = dict(simulation_time=t, carla_elapsed_seconds=snap.timestamp.elapsed_seconds,
                   frame=snap.frame, ego_speed_mps=speed, ego_speed_kmh=speed*3.6,
                   planning_target_velocity=errors['target'], max_trajectory_target_velocity=max(q['speed'] for q in points),
                   x=p['x'], y=p['y'], yaw=p['yaw'], route_s_m=hit['s_m'],
                   signal_2413=str(self.lights['2413'].get_state()), signal_2395=str(self.lights['2395'].get_state()),
                   distance_to_2413_stop_line_m=self.stop_s['2413']-front_s,
                   distance_to_2395_stop_line_m=self.stop_s['2395']-front_s,
                   parking_approach_distance_m=math.hypot(p['x']-self.goal['x'], p['y']-self.goal['y']),
                   cte_m=errors['cte'], yaw_error_rad=errors['yaw_error'], trajectory_age_s=age,
                   current_external_limit_mps=self.current_limit, engaged=self.engaged)
        for key in ('path_optimizer', 'motion_velocity', 'smoother_input', 'smoother_output'):
            trajectory = self.trajectories.get(key)
            fresh = time.monotonic()-self.received.get(key, -math.inf) < 2.
            row[key+'_max_mps'] = max((q.longitudinal_velocity_mps for q in trajectory.points), default=None) if trajectory and fresh else None
        if self.writer is None:
            self.writer = csv.DictWriter(self.csv, fieldnames=list(row))
            self.writer.writeheader()
        self.writer.writerow(row)
        self.csv.flush()
        self.rows.append(row)
        if t-self.last_reference >= .5:
            self.last_reference = t
            closest = min(range(len(points)), key=lambda i: (p['x']-points[i]['x'])**2+(p['y']-points[i]['y'])**2)
            try:
                reference = road_reference(message, start_index=closest)
                self.reference_count += 1
                self.reference_file.write(json.dumps(dict(simulation_time=t, trajectory_id=reference.trajectory_id,
                    points=[dict(x=q.x, y=q.y, yaw=q.yaw, v_ref=q.v_ref, curvature=q.curvature,
                                 is_stop=q.is_stop, is_final_goal=q.is_final_goal) for q in reference.points]))+'\n')
            except ValueError as error:
                self.reference_errors.append(dict(simulation_time=t, error=str(error)))
            self.reference_file.flush()
        if time.monotonic()-self.last_print > 10.:
            self.last_print = time.monotonic()
            print(f"ROAD t={t:.2f} speed={speed:.2f} target={errors['target']:.2f} "
                  f"2413={row['signal_2413']} remaining={row['distance_to_2413_stop_line_m']:.2f}", flush=True)

    def disengage(self):
        for _ in range(5):
            self.disengage_pub.publish(Engage(engage=False))
            self.spin(.1)

    def wait_stopped(self):
        deadline, since = time.monotonic()+20., None
        while time.monotonic() < deadline:
            self.spin(.1)
            if self.ego.get_velocity().length() < .05 and not self.engaged:
                since = time.monotonic() if since is None else since
                if time.monotonic()-since >= .5:
                    return
            else:
                since = None
        raise RuntimeError('Cannot restore smoother while ego/road ownership is not stopped')

    def summary(self, signal_report):
        # Exclude the existing manager's reset/drop/settle before engagement.
        # Raw unengaged rows remain available in the CSV for an honest audit.
        rows = [r for r in self.rows if r['engaged']]
        maxima = {key: max((r[key] for r in rows if r.get(key) is not None), default=None)
                  for key in ('ego_speed_mps', 'max_trajectory_target_velocity', 'planning_target_velocity',
                              'path_optimizer_max_mps', 'motion_velocity_max_mps', 'smoother_input_max_mps',
                              'smoother_output_max_mps')}
        moving = [(a, b) for a, b in zip(rows, rows[1:]) if a['ego_speed_mps'] > .3
                  and 0 < b['simulation_time']-a['simulation_time'] < 1.]
        duration = sum(b['simulation_time']-a['simulation_time'] for a, b in moving)
        mean = sum(a['ego_speed_mps']*(b['simulation_time']-a['simulation_time']) for a, b in moving)/duration if duration else None
        red = [r for r in rows if r['signal_2413'] == 'Red' and r['distance_to_2413_stop_line_m'] >= 0]
        approach = min(red, key=lambda r: abs(r['distance_to_2413_stop_line_m']-30.)) if red else None
        crossing = next((b for a, b in zip(rows, rows[1:])
                         if a['distance_to_2395_stop_line_m'] >= 0 > b['distance_to_2395_stop_line_m']), None)
        arrival = next((r for r in rows if r['parking_approach_distance_m'] <= 2.), None)
        return dict(max_target_speed_mps=maxima['max_trajectory_target_velocity'],
                    max_actual_speed_mps=maxima['ego_speed_mps'], average_moving_speed_mps=mean,
                    average_moving_definition='engaged simulation-time-weighted samples >0.3 m/s; excludes gaps >=1s',
                    stage_maxima=maxima, approach_2413_at_30m=approach,
                    stop_2413_remaining_m=signal_report.get('stop_line_remaining_m'),
                    green_restart_latency_s=signal_report.get('restart_latency_s'),
                    crossing_2395=crossing, parking_approach_arrival_within_2m=arrival,
                    reference_samples=self.reference_count, reference_errors=self.reference_errors,
                    inventory_samples=self.inventory_count, road_sample_count=len(rows),
                    limiting_factors='Compare upstream stage maxima, curvature and signal distances in road_telemetry.csv; no limits relaxed')

    def close(self):
        self.sensor.stop()
        if not self.sensor.destroy():
            raise RuntimeError('Owned collision sensor cleanup failed')
        self.csv.close()
        self.actor_file.close()
        self.reference_file.close()
