#!/usr/bin/env python3
"""Staged LIVE evidence for truth objects -> Stock planning -> physical ego.

Owns only its explicitly spawned NPCs, collision sensors and child experiment.
The existing CARLA interface remains the sole ego control/tick writer.
"""
import argparse
import csv
import hashlib
from datetime import datetime, timezone
import json
import math
import os
from pathlib import Path
import re
import signal
import subprocess
import sys
import time

import carla
import rclpy
from rclpy.node import Node
from rclpy.signals import SignalHandlerOptions
from rclpy.qos import QoSProfile, DurabilityPolicy
from autoware_perception_msgs.msg import PredictedObjects
from autoware_planning_msgs.msg import Trajectory
from autoware_vehicle_msgs.msg import Engage
from std_msgs.msg import String
import yaml

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT/'ros2_ws/src/project_support'))
from project_support.npc_scenario import (pose_at, actor_pose, speed, drive_npc, bumper_gap,
    ReferenceProjection, restored_zero_sample)
from project_support.traffic_signal_mapping import project
from project_support.parking_scene import snapshot_ready, clean_scene
from project_support.carla_ground_truth_objects import object_uuid, TOPIC

FIXTURE = ROOT/'configs/generated/validation/candidate_0136_verified'


def seconds(stamp):
    return stamp.sec+stamp.nanosec*1e-9


def verify_reverse_parking(parking, maneuver, config_name, config_sha):
    """Do not accept a legacy/default parking run for an explicit reverse mission."""
    target, expected = parking.get('target_pose', {}), maneuver['goal_pose']
    if (parking.get('source_sha256', {}).get(config_name) != config_sha
            or any(k not in target for k in ('x', 'y', 'yaw'))
            or math.hypot(target['x']-expected['x'], target['y']-expected['y']) > 1e-6
            or abs(math.atan2(math.sin(target['yaw']-expected['yaw']),
                              math.cos(target['yaw']-expected['yaw']))) > 1e-6):
        raise RuntimeError('Reverse parking configuration/target evidence mismatch')
    directions = parking.get('directions', [])
    if (len(directions) < 2 or directions[0] != 1 or directions[-1] != -1
            or any(a != -b for a, b in zip(directions, directions[1:]))
            or not parking.get('actual_reverse_movement_observed')
            or parking.get('reverse_distance_m', 0.) <= .5
            or any(parking.get('segment_motion_distance_m', {}).get(i, 0.) <= .5
                   for i in range(len(directions)))):
        raise RuntimeError('Reverse parking physical segment evidence missing')
    expected_changes = list(zip(directions, directions[1:]))
    confirmed, actual = parking.get('GEAR_CHANGES', []), parking.get('actual_gear_transitions', [])
    if ([(e['from_gear'], e['to_gear']) for e in confirmed] != expected_changes
            or [(e['from_gear'], e['to_gear']) for e in actual] != expected_changes
            or any(e['confirmed_hold_s'] < .2 or e['speed_mps'] >= .08 for e in confirmed)
            or any(max(e['speed_mps'], e['previous_speed_mps']) >= .08 or e['previous_brake'] < .99
                   for e in actual)):
        raise RuntimeError('Reverse parking brake-held actual gear evidence missing/unsafe')


class Validation(Node):
    def __init__(self, args):
        super().__init__('npc_validation', parameter_overrides=[rclpy.parameter.Parameter('use_sim_time', value=True)])
        self.args = args
        self.path = yaml.safe_load((FIXTURE/'validation.yaml').read_text())['candidate']['reference_path']
        self.projection = ReferenceProjection(self.path)
        self.trajectory_cache = {}
        self.out = ROOT/'results/npc'/datetime.now(timezone.utc).strftime('%Y%m%dT%H%M%S_%fZ')
        self.out.mkdir(parents=True)
        self.report = dict(stage=args.stage, status='RUNNING', GROUND_TRUTH_BRIDGE='FAILED',
            LEAD_SLOWDOWN='NOT_RUN', LEAD_STOP='NOT_RUN', EGO_RESUME='NOT_RUN',
            COLLISIONS=0, collisions=[], events=[], npc_actors=[], BACKGROUND_NPC_COUNT=0,
            evidence_directory=str(self.out), reference_path_source=str(FIXTURE/'validation.yaml'),
            lead_spawn_distance_m=24., lead_target_speed_mps=1.8,
            SIGNAL='NOT_RUN', PARKING='NOT_RUN', FULL_MISSION='NOT_RUN',
            following_distance_basis='actual CARLA front/rear bbox vertices projected onto reference path')
        source_files = ['scripts/run_npc_validation.py', 'scripts/run_full_mission_npc.sh',
            'scripts/run_full_mission_parking.sh', 'scripts/run_parking.py',
            'scripts/full_mission_parking.py',
            'ros2_ws/src/project_support/launch/full_mission_npc.launch.py']
        source_files += ['ros2_ws/src/project_support/project_support/'+name+'.py' for name in
            ('carla_ground_truth_objects', 'npc_scenario', 'dummy_planning_inputs', 'baseline_manager',
             'hybrid_astar_parking', 'parking_control', 'parking_scene', 'parking_maneuver')]
        source_files += [str(p.relative_to(ROOT)) for p in (FIXTURE/'validation.yaml', FIXTURE/'realistic_parking_scene.yaml')]
        if args.maneuver_config:
            source_files.append(str(args.maneuver_config))
            self.report['maneuver_config'] = str(args.maneuver_config)
        self.report['source_sha256'] = {p: hashlib.sha256((ROOT/p).read_bytes()).hexdigest() for p in source_files}
        self.actors, self.sensors, self.children, self.logs = [], [], [], []
        self.objects = self.trajectory = self.upstream = self.module = None
        self.bridge = None
        self.engaged = False
        self.received = {}
        self.lead = self.ego = None
        self.state = 'WAIT_START'
        self.stop_anchor = self.stop_command_time = self.resume_command_time = None
        self.stopped_trajectory = []
        self.last_frame = -1
        self.last_sample_time = -1.
        self.peak = self.slow_since = self.stop_since = self.resume_since = None
        self.start_wall = time.monotonic()
        self.last_print = 0.
        self.bad_bridge_since = None
        self.rows = []
        for name, topic, kind in [
            ('objects', TOPIC, PredictedObjects), ('trajectory', '/planning/trajectory', Trajectory),
            ('upstream', '/planning/scenario_planning/lane_driving/motion_planning/path_optimizer/trajectory', Trajectory),
            ('module', '/planning/scenario_planning/lane_driving/motion_planning/motion_velocity_planner/debug/obstacle_stop/trajectory', Trajectory)]:
            self.create_subscription(kind, topic, lambda m, n=name: self.receive(n, m), 1)
        self.create_subscription(String, '/ground_truth_objects/status',
            lambda m: self.receive('bridge', json.loads(m.data)),
            QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.create_subscription(Engage, '/api/autoware/get/engage',
            lambda m: setattr(self, 'engaged', m.engage),
            QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))

    def receive(self, name, message):
        setattr(self, name, message)
        self.received[name] = time.monotonic()
        if self.state == 'COMPLETE':
            return
        if name in ('trajectory', 'upstream', 'module') and message.points:
            ss = self.projection.distances([[p.pose.position.x, p.pose.position.y] for p in message.points])
            self.trajectory_cache[name] = list(zip(ss.tolist(), [p.longitudinal_velocity_mps for p in message.points]))
        elif name in ('trajectory', 'upstream', 'module'):
            self.trajectory_cache.pop(name, None)

    def event(self, name, **data):
        entry = dict(event=name, sim_time=self.get_clock().now().nanoseconds/1e9, **data)
        self.report['events'].append(entry)
        print(json.dumps({k: v for k, v in entry.items() if k != 'trajectory_samples'}), flush=True)
        self.save()

    def save(self):
        (self.out/'result.yaml').write_text(yaml.safe_dump(self.report, sort_keys=False))

    def spin_for(self, duration):
        end = time.monotonic()+duration
        while time.monotonic() < end:
            rclpy.spin_once(self, timeout_sec=.05)

    def collision_sensor(self, actor):
        sensor = self.world.spawn_actor(self.world.get_blueprint_library().find('sensor.other.collision'),
            carla.Transform(), attach_to=actor)
        def hit(event):
            self.report['collisions'].append(dict(actor=actor.id, other=event.other_actor.id,
                type=event.other_actor.type_id, frame=event.frame))
            self.report['COLLISIONS'] = len(self.report['collisions'])
        sensor.listen(hit)
        self.sensors.append(sensor)

    def spawn(self, pose, role, color):
        bp = self.world.get_blueprint_library().find('vehicle.lincoln.mkz_2020')
        bp.set_attribute('role_name', role)
        if bp.has_attribute('color'):
            bp.set_attribute('color', color)
        transform = carla.Transform(carla.Location(pose['x'], -pose['y'], pose['z']+.3),
            carla.Rotation(yaw=-math.degrees(pose['yaw'])))
        actor = self.world.try_spawn_actor(bp, transform)
        if actor is None:
            raise RuntimeError(f'Cannot spawn {role} at reference/map derived pose')
        self.actors.append(actor)
        actor.set_autopilot(False)
        actor.apply_control(carla.VehicleControl(brake=1., hand_brake=True))
        self.collision_sensor(actor)
        self.report['npc_actors'].append(dict(id=actor.id, role=role, model=actor.type_id, spawn_pose=pose))
        return actor

    def setup(self):
        self.client = carla.Client('127.0.0.1', 2000)
        self.client.set_timeout(3.)
        self.world = self.client.get_world()
        snapshot_ready(self.world)
        self.spin_for(.3)
        self.report['previous_parking_scene_cleaned'] = clean_scene(self.world)
        vehicles = self.world.get_actors().filter('vehicle.*')
        if any(a.attributes.get('role_name', '').startswith('npc_validation_') for a in vehicles):
            raise RuntimeError('Stale NPC scene: run clean first')
        egos = [a for a in vehicles if a.attributes.get('role_name') == 'ego_vehicle']
        if len(egos) != 1:
            raise RuntimeError('Start exactly one NPC stack first')
        self.ego = egos[0]
        if speed(self.ego) > .1:
            raise RuntimeError('Ego must be stopped before starting a validation')
        self.collision_sensor(self.ego)
        start_distance = math.hypot(actor_pose(self.ego)['x']-self.path[0]['x'],
                                    actor_pose(self.ego)['y']-self.path[0]['y'])
        if start_distance > 5.:
            if self.args.stage == 'bridge':
                raise RuntimeError('Bridge-only fixture requires ego at road start; restart the NPC stack')
            # Let the existing manager perform its own stopped reset. Never
            # teleport ego from the NPC controller or spawn on top of ego.
            self.start_road()
            deadline = time.monotonic()+120.
            while True:
                self.spin_for(.05)
                pose = actor_pose(self.ego)
                if math.hypot(pose['x']-self.path[0]['x'], pose['y']-self.path[0]['y']) < 1. and not self.engaged:
                    break
                if time.monotonic() > deadline or self.child.poll() is not None:
                    raise RuntimeError('Existing road manager did not reset ego to candidate start')
        self.lead = self.spawn(pose_at(self.path, 24.), 'npc_validation_lead', '160,30,25')
        self.background = []
        self.spin_for(2.)
        if speed(self.lead) > .03:
            raise RuntimeError('Lead did not settle')
        self.report['lead_actual_spawn_pose'] = actor_pose(self.lead)
        self.event('SCENE_READY', lead_actor=self.lead.id)
        good = 0
        for _ in range(150):
            self.spin_for(.1)
            if self.check_bridge():
                good += 1
                if good >= 10:
                    self.report['GROUND_TRUTH_BRIDGE'] = 'SUCCESS'
                    self.event('BRIDGE_VERIFIED', samples=good, publishers=self.count_publishers(TOPIC))
                    return
        raise RuntimeError('Ground truth bridge did not pass actual actor/schema/freshness checks')

    def check_bridge(self):
        if self.objects is None or not self.bridge or not self.bridge.get('ready'):
            return False
        now = self.get_clock().now().nanoseconds/1e9
        if self.count_publishers(TOPIC) != 1 or self.objects.header.frame_id != 'map':
            return False
        if not -.1 <= now-seconds(self.objects.header.stamp) < .5:
            return False
        if any(list(o.object_id.uuid) == object_uuid(self.world.id, self.ego.id) for o in self.objects.objects):
            raise RuntimeError('Bridge published ego')
        matches = [o for o in self.objects.objects if list(o.object_id.uuid) == object_uuid(self.world.id, self.lead.id)]
        if len(matches) != 1:
            return False
        obj = matches[0]
        center = self.lead.get_transform().transform(self.lead.bounding_box.location)
        p = obj.kinematics.initial_pose_with_covariance.pose.position
        error = math.hypot(p.x-center.x, p.y+center.y)
        dimensions = obj.shape.dimensions
        velocity = obj.kinematics.initial_twist_with_covariance.twist.linear
        ok = (error < 1.0 and obj.classification[0].label == obj.classification[0].CAR
            and obj.existence_probability == 1.0 and len(obj.kinematics.predicted_paths[0].path) > 1
            and abs(dimensions.x-2*self.lead.bounding_box.extent.x) < .01
            and abs(dimensions.y-2*self.lead.bounding_box.extent.y) < .01
            and abs(math.hypot(velocity.x, velocity.y)-speed(self.lead)) < .6)
        if ok:
            self.report['bridge_evidence'] = dict(stamp_age_s=now-seconds(self.objects.header.stamp),
                actor_pose_error_m=error, uuid=bytes(obj.object_id.uuid).hex(), frame_id='map',
                dimensions=[dimensions.x, dimensions.y, dimensions.z],
                body_velocity=[velocity.x, velocity.y, velocity.z], subscribers=self.count_subscribers(TOPIC))
        return ok

    def start_road(self):
        if self.args.stage == 'mission':
            self.prior_signals = set((ROOT/'results/stock/full_mission_signal_validation').glob('*/traffic_signal_validation.yaml'))
            command = ['bash', 'scripts/run_full_mission_parking.sh', 'scene-mission']
            if self.args.maneuver_config:
                command += ['--maneuver-config', str(self.args.maneuver_config),
                            '--output-dir', 'results/parking/reverse_validation']
            if self.args.keep_parking_scene:
                command.append('--keep-parking-scene')
        else:
            # Keep the proven route/goal. B-D end through normal manager cleanup
            # immediately after interaction evidence, before the signal zone.
            command = ['bash', 'scripts/run_full_mission_parking.sh', 'experiment',
                f'results_dir:={self.out}/road', 'shutdown_on_complete:=true']
        log = (self.out/'mission.log').open('w')
        self.logs.append(log)
        self.child = subprocess.Popen(command, cwd=ROOT, stdout=log, stderr=subprocess.STDOUT, start_new_session=True)
        self.children.append(self.child)
        self.event('ROAD_STARTED', command=command)

    def trajectory_evidence(self, name, ego_s, lead_s):
        values = self.trajectory_cache.get(name)
        if not values:
            return None, False
        nearest = min(values, key=lambda sv: abs(sv[0]-ego_s))
        # Stops at lead's rear + nominal 5 m margin; excludes goal/signal stops.
        stop = any(abs(v) < .05 and ego_s-2 < s < lead_s-1 and s > lead_s-16 for s, v in values)
        return (nearest[1] if abs(nearest[0]-ego_s) < 1. else None), stop

    def step(self):
        snapshot = self.world.get_snapshot()
        if snapshot.frame == self.last_frame or snapshot.timestamp.elapsed_seconds-self.last_sample_time < .095:
            return
        self.last_frame = snapshot.frame
        self.last_sample_time = snapshot.timestamp.elapsed_seconds
        now = self.get_clock().now().nanoseconds/1e9
        ego_s = project(actor_pose(self.ego), self.path)['s_m']
        ego_speed = speed(self.ego)
        if self.report['COLLISIONS']:
            raise RuntimeError('CARLA collision sensor triggered')
        if self.state == 'COMPLETE':
            self.report['ego_max_speed_mps'] = max(self.report.get('ego_max_speed_mps', 0.), ego_speed)
            self.report['ego_min_speed_mps'] = min(self.report.get('ego_min_speed_mps', ego_speed), ego_speed)
            if time.monotonic()-self.last_print > 5:
                self.last_print = time.monotonic()
                print(json.dumps(dict(state='SIGNAL_AND_PARKING', ego_s=ego_s,
                    ego_speed=ego_speed, collisions=self.report['COLLISIONS'])), flush=True)
            return
        lead_s = project(actor_pose(self.lead), self.path)['s_m']
        lead_speed = speed(self.lead)
        gap = bumper_gap(self.ego, self.lead, self.path)
        target, planned_stop = self.trajectory_evidence('trajectory', ego_s, lead_s)
        upstream, _ = self.trajectory_evidence('upstream', ego_s, lead_s)
        module_target, module_stop = self.trajectory_evidence('module', ego_s, lead_s)
        values = self.trajectory_cache.get('trajectory', [])
        restored = restored_zero_sample(self.stopped_trajectory, values, ego_s)
        anchor_velocity = restored[1] if restored else None
        bridge_ok = self.check_bridge()
        self.bad_bridge_since = None if bridge_ok else (self.bad_bridge_since or time.monotonic())
        fresh = (self.trajectory is not None and -.1 <= now-seconds(self.trajectory.header.stamp) < 2.
                 and time.monotonic()-self.received.get('trajectory', 0.) < 1.)
        if self.state == 'WAIT_START':
            if self.engaged and ego_s < 6:
                self.state = 'SLOW'
                self.peak = ego_speed
                self.event('LEAD_DRIVE', ego_s=ego_s, lead_s=lead_s)
            else:
                drive_npc(self.lead, self.path, 0., carla)
                if time.monotonic()-self.last_print > 3:
                    self.last_print = time.monotonic()
                    print(json.dumps(dict(state=self.state, ego_s=ego_s, ego_speed=ego_speed,
                        engaged=self.engaged, trajectory_fresh=fresh)), flush=True)
                return
        if self.bad_bridge_since is not None and time.monotonic()-self.bad_bridge_since > 1.:
            raise RuntimeError('Ground truth identity/frame/shape/velocity/publisher checks failed during driving')
        if max(ego_s, lead_s) > 72 and self.state not in ('EXIT', 'COMPLETE'):
            raise RuntimeError('NPC evidence not completed safely before signal 2413')
        if gap < 1.5:
            raise RuntimeError('Following gap below 1.5 m safety threshold')
        if not bridge_ok or not fresh:
            if time.monotonic()-self.received.get('objects', 0.) > 1.:
                raise RuntimeError('Objects stream stale during driving')
        self.peak = max(self.peak or 0., ego_speed)
        self.report['MIN_FOLLOWING_DISTANCE'] = min(self.report.get('MIN_FOLLOWING_DISTANCE', gap), gap)
        self.report['ego_max_speed_mps'] = max(self.report.get('ego_max_speed_mps', 0.), ego_speed)
        self.report['ego_min_speed_mps'] = min(self.report.get('ego_min_speed_mps', ego_speed), ego_speed)
        lead_target = 1.8
        if self.state == 'SLOW':
            slow = (bridge_ok and target is not None and upstream is not None
                and module_stop and target < upstream-.5 and self.peak > 2.6
                and ego_speed < self.peak-.5 and ego_speed < 2.6 and 1.2 < lead_speed < 2.3)
            self.slow_since = (self.slow_since if self.slow_since is not None else now) if slow else None
            if fresh and self.slow_since is not None and now-self.slow_since >= 1.:
                self.report['LEAD_SLOWDOWN'] = 'SUCCESS'
                self.event('EGO_SLOWDOWN_VERIFIED', ego_speed=ego_speed, ego_peak=self.peak,
                    trajectory_target=target, upstream_target=upstream, module_stop=module_stop,
                    gap_m=gap, ego_s=ego_s, lead_s=lead_s)
                if self.args.stage == 'slow':
                    self.state = 'EXIT'
                else:
                    self.state = 'STOP'
                    self.stop_command_time = now
                    self.event('LEAD_STOP_COMMAND', ego_s=ego_s, lead_s=lead_s)
        if self.state == 'STOP':
            lead_target = 0.
            stopped = bridge_ok and lead_speed < .05 and ego_speed < .08
            self.stop_since = (self.stop_since if self.stop_since is not None else now) if stopped else None
            stop_points = [s for s, v in values if abs(v) < .01 and ego_s+.5 < s < lead_s-1 and s > lead_s-16]
            if (fresh and planned_stop and module_stop and stop_points and self.stop_since is not None
                    and now-self.stop_since >= 2. and seconds(self.trajectory.header.stamp) >= self.stop_command_time):
                self.stop_anchor = min(stop_points)
                self.stopped_trajectory = [(s, v) for s, v in values if ego_s < s < lead_s]
                self.report['LEAD_STOP'] = 'SUCCESS'
                self.event('EGO_STOP_VERIFIED', stable_s=now-self.stop_since, ego_speed=ego_speed,
                    lead_speed=lead_speed, trajectory_target=target, gap_m=gap, ego_s=ego_s, lead_s=lead_s,
                    trajectory_stop_s=self.stop_anchor, trajectory_stop_velocity=0.0,
                    trajectory_samples=[(s, v) for s, v in values if ego_s-2 < s < lead_s+2])
                self.state = 'RESUME'
                self.resume_command_time = now
                self.event('LEAD_RESUME_COMMAND')
        if self.state == 'RESUME':
            lead_target = 1.8
            resumed = bridge_ok and ego_speed > .6 and lead_speed > 1.2
            self.resume_since = (self.resume_since if self.resume_since is not None else now) if resumed else None
            if (fresh and self.resume_since is not None and now-self.resume_since >= 1.
                    and anchor_velocity is not None and anchor_velocity > .3
                    and seconds(self.trajectory.header.stamp) >= self.resume_command_time):
                self.report['EGO_RESUME'] = 'SUCCESS'
                self.event('EGO_RESUME_VERIFIED', ego_speed=ego_speed, lead_speed=lead_speed,
                    trajectory_target=target, ego_s=ego_s, lead_s=lead_s, gap_m=gap,
                    former_stop_s=restored[0], former_stop_velocity=anchor_velocity,
                    trajectory_samples=[(s, v) for s, v in values if ego_s-2 < s < lead_s+2])
                self.state = 'EXIT'
        if self.state == 'EXIT':
            # Verified interaction is over. Retire before 2413, explicitly recorded,
            # so an additional lead stop cannot contaminate the signal validation.
            lead_target = 5.0
            if lead_s > 72 or gap > 22:
                self.event('LEAD_SCENE_END', ego_s=ego_s, lead_s=lead_s, gap_m=gap,
                    reason='Interaction verified; remove lead before independent 2413 validation')
                self.lead.apply_control(carla.VehicleControl(brake=1.))
                self.remove_actor(self.lead)
                self.state = 'COMPLETE'
                return
        drive_npc(self.lead, self.path, lead_target, carla)
        row = dict(sim_time=now, state=self.state, ego_s=ego_s, lead_s=lead_s,
            ego_speed=ego_speed, lead_speed=lead_speed, lead_target=lead_target, gap_m=gap,
            trajectory_target=target, upstream_target=upstream, module_target=module_target,
            trajectory_stop=planned_stop, module_stop=module_stop, bridge_ok=bridge_ok, fresh=fresh)
        row['former_stop_velocity'] = anchor_velocity
        self.rows.append(row)
        if time.monotonic()-self.last_print > 2:
            self.last_print = time.monotonic()
            print(json.dumps(row), flush=True)
            self.save()

    def remove_actor(self, actor):
        for sensor in list(self.sensors):
            if sensor.parent and sensor.parent.id == actor.id:
                sensor.stop()
                sensor.destroy()
                self.sensors.remove(sensor)
        actor.destroy()
        self.actors.remove(actor)

    def run(self):
        self.setup()
        if self.args.stage == 'bridge':
            self.report['status'] = 'SUCCESS'
            return
        if self.args.stage in ('background', 'mission'):
            self.setup_background()
        if not self.children:
            self.start_road()
        while time.monotonic()-self.start_wall < (650 if self.args.stage == 'mission' else 240):
            rclpy.spin_once(self, timeout_sec=.02)
            self.step()
            self.drive_background()
            if self.state == 'COMPLETE' and self.args.stage != 'mission':
                self.report['status'] = 'SUCCESS'
                self.report['road_scope'] = 'Lead interaction only; normal disengage before 2413'
                return
            if self.child.poll() is not None:
                if self.child.returncode != 0 or self.state != 'COMPLETE':
                    raise RuntimeError(f'Road process ended ({self.child.returncode}) with NPC state {self.state}')
                if self.args.stage == 'mission':
                    self.collect_full_mission()
                self.report['status'] = 'SUCCESS'
                return
        raise RuntimeError('NPC validation timeout')

    def collect_full_mission(self):
        matches = re.findall(r'Logs: (results/parking/mission_\S+)', (self.out/'mission.log').read_text())
        if len(matches) != 1:
            raise RuntimeError('Cannot identify this run\'s parking mission evidence')
        mission = ROOT/matches[0]
        result_paths = re.findall(r'^RESULT (\S+/result.yaml)', (mission/'parking.log').read_text(), re.MULTILINE)
        signals = set((ROOT/'results/stock/full_mission_signal_validation').glob('*/traffic_signal_validation.yaml'))-self.prior_signals
        if len(result_paths) != 1 or len(signals) != 1:
            raise RuntimeError('Ambiguous signal/parking evidence for this run')
        parking_file, signal_file = Path(result_paths[0]), signals.pop()
        parking, signals = yaml.safe_load(parking_file.read_text()), yaml.safe_load(signal_file.read_text())
        self.report.update(signal_evidence_file=str(signal_file), parking_evidence_file=str(parking_file),
            FINAL_PARKING_POSITION_ERROR=parking.get('PARKING_FINAL_POSITION_ERROR'),
            FINAL_PARKING_YAW_ERROR=parking.get('PARKING_FINAL_YAW_ERROR'),
            SIGNAL='SUCCESS' if signals['status'] == 'TRAFFIC_SIGNAL_VERIFIED' and not signals['restoration_errors'] else 'FAILED',
            PARKING=parking['PARKING_DRIVE'], parking_barriers_restored=parking['barriers_restored'],
            parking_target=parking['target_pose'])
        if (self.report['SIGNAL'] != 'SUCCESS' or self.report['PARKING'] != 'SUCCESS'
                or parking['COLLISIONS'] or not parking['barriers_restored'] or parking.get('cleanup_errors')):
            raise RuntimeError('Signal/parking regression in integrated NPC run')
        if self.args.maneuver_config:
            name = str(self.args.maneuver_config)
            maneuver = yaml.safe_load((ROOT/self.args.maneuver_config).read_text())
            verify_reverse_parking(parking, maneuver, name, self.report['source_sha256'][name])
            self.report['reverse_parking'] = {k: parking[k] for k in (
                'directions', 'cusps', 'GEAR_CHANGES', 'actual_gear_transitions',
                'forward_distance_m', 'reverse_distance_m', 'max_reverse_speed_mps',
                'final_speed_mps', 'stable_goal_hold_s', 'final_slot_valid',
                'minimum_clearance_m', 'minimum_clearance_basis', 'collision_count')}
        self.report['FULL_MISSION'] = 'SUCCESS'

    def setup_background(self):
        def waypoint_pose(wp):
            t = wp.transform
            return dict(x=t.location.x, y=-t.location.y, z=t.location.z,
                        yaw=-math.radians(t.rotation.yaw))
        town = self.world.get_map()
        adjacent = []
        for p in self.path:
            if p['distance_from_start_m'] > 72:
                break
            wp = town.get_waypoint(carla.Location(p['x'], -p['y'], p['z']), project_to_road=False)
            left = wp.get_left_lane() if wp else None
            if not left or left.lane_type != carla.LaneType.Driving or left.lane_id*wp.lane_id <= 0:
                raise RuntimeError('No continuous same-direction adjacent lane')
            q = waypoint_pose(left)
            if project(q, self.path)['error_m'] < 3.2:
                raise RuntimeError('Adjacent lane candidate overlaps ego corridor')
            adjacent.append(q)
        for index, distance in enumerate((10., 32.)):
            actor = self.spawn(pose_at(adjacent, distance), f'npc_validation_adjacent_{index+1}', '30,65,100')
            self.background.append(dict(actor=actor, path=adjacent, target_speed=1.6,
                                        retire_s=distance+16., moving_frames=0))
        # One other-road car follows a deterministic finite lane section with
        # every sample at least 12 m from the mission route; no random TM turns.
        candidates = sorted(town.get_spawn_points(), key=lambda t: (t.location.x, t.location.y, t.rotation.yaw))
        other_path = None
        for transform in candidates:
            wp = town.get_waypoint(transform.location)
            p = waypoint_pose(wp)
            radius = math.hypot(p['x']-self.path[0]['x'], p['y']-self.path[0]['y'])
            if wp.is_junction or not 15 < project(p, self.path)['error_m'] < 45 or radius > 90:
                continue
            route = [p]
            current = wp
            for _ in range(20):
                choices = sorted(current.next(2.), key=lambda w: (w.road_id, w.lane_id, w.s))
                if not choices:
                    break
                current = choices[0]
                q = waypoint_pose(current)
                if current.is_junction or project(q, self.path)['error_m'] < 12:
                    break
                route.append(q)
            if len(route) >= 12:
                other_path = route
                break
        if other_path is None:
            raise RuntimeError('No isolated background road section')
        actor = self.spawn(other_path[0], 'npc_validation_other_1', '80,80,85')
        self.background.append(dict(actor=actor, path=other_path, target_speed=1.6, retire_s=18., moving_frames=0))
        self.report['BACKGROUND_NPC_COUNT'] = len(self.background)
        self.report['background_paths'] = [dict(role=b['actor'].attributes['role_name'],
            path=b['path'], target_speed=b['target_speed'], stop_at_path_s=b['retire_s']) for b in self.background]
        self.event('BACKGROUND_READY', count=len(self.background), deterministic=True,
                   placement='CARLA same-direction adjacent lane centers and isolated map spawn lane')

    def drive_background(self):
        now = self.get_clock().now().nanoseconds/1e9
        if now-getattr(self, 'last_background_time', -1.) < .095:
            return
        self.last_background_time = now
        for item in self.background:
            actor = item['actor']
            s = project(actor_pose(actor), item['path'])['s_m']
            target = item['target_speed'] if self.engaged and s < item['retire_s'] else 0.
            if speed(actor) > .5:
                item['moving_frames'] += 1
            drive_npc(actor, item['path'], target, carla)

    def close(self):
        # Stop the experiment through its normal disengage/clear-route cleanup.
        for child in self.children:
            if child.poll() is None:
                os.killpg(child.pid, signal.SIGINT)
                try:
                    child.wait(timeout=25.)
                except subprocess.TimeoutExpired:
                    self.report.setdefault('cleanup_errors', []).append('Child did not finish normal cleanup')
                    os.killpg(child.pid, signal.SIGTERM)
                    child.wait(timeout=10.)
        for actor in self.actors:
            try:
                if actor.is_alive:
                    actor.apply_control(carla.VehicleControl(brake=1., hand_brake=True))
            except Exception as error:
                self.report.setdefault('cleanup_errors', []).append(str(error))
        for sensor in self.sensors:
            try:
                if sensor.is_alive:
                    sensor.stop()
                    sensor.destroy()
            except Exception as error:
                self.report.setdefault('cleanup_errors', []).append(str(error))
        for actor in self.actors:
            try:
                if actor.is_alive:
                    actor.destroy()
            except Exception as error:
                self.report.setdefault('cleanup_errors', []).append(str(error))
        if getattr(self, 'background', None):
            self.report['background_motion_verified'] = {b['actor'].id: b['moving_frames'] for b in self.background}
            if self.report['status'] == 'SUCCESS' and not all(b['moving_frames'] > 10 for b in self.background):
                self.report.update(status='FAILED', error='Background vehicle did not actually drive')
        for stream in self.logs:
            stream.close()
        if self.children and self.ego is not None and self.ego.is_alive:
            deadline = time.monotonic()+5.
            while time.monotonic() < deadline:
                self.spin_for(.1)
                if not self.engaged and speed(self.ego) < .05:
                    break
            self.report['ego_disengaged_and_stopped'] = not self.engaged and speed(self.ego) < .05
            if not self.report['ego_disengaged_and_stopped']:
                self.report.update(status='FAILED', cleanup_errors=['Ego did not disengage and stop'])
        if self.rows:
            with (self.out/'telemetry.csv').open('w') as stream:
                writer = csv.DictWriter(stream, fieldnames=list(self.rows[0]))
                writer.writeheader()
                writer.writerows(self.rows)
            moving = [r['lead_speed'] for r in self.rows if r['state'] == 'SLOW' and r['lead_speed'] > 1.2]
            if moving:
                self.report['lead_slow_speed_mean_mps'] = sum(moving)/len(moving)
            self.report['telemetry_file'] = str(self.out/'telemetry.csv')
        if self.report['COLLISIONS'] or self.report.get('cleanup_errors'):
            self.report['status'] = 'FAILED'
        if self.args.stage == 'mission' and self.report['status'] != 'SUCCESS':
            self.report['FULL_MISSION'] = 'FAILED'
        self.save()
        print(f'RESULT {self.out}/result.yaml {self.report["status"]}', flush=True)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('stage', choices=['bridge', 'slow', 'stop', 'background', 'mission', 'clean', 'preflight'])
    parser.add_argument('--keep-parking-scene', action='store_true')
    parser.add_argument('--maneuver-config', type=Path, help='Explicit reverse maneuver for the full mission only')
    args = parser.parse_args()
    if args.maneuver_config and args.stage != 'mission':
        parser.error('--maneuver-config requires mission')
    if args.stage in ('clean', 'preflight'):
        client = carla.Client('127.0.0.1', 2000)
        client.set_timeout(3.)
        world = client.get_world()
        snapshot_ready(world, allow_bootstrap_tick=True)
        actors = world.get_actors()
        if args.stage == 'preflight':
            if any(a.attributes.get('role_name') == 'ego_vehicle' for a in actors.filter('vehicle.*')):
                raise RuntimeError('Existing ego: reuse its NPC stack or stop that stack first')
            if world.get_map().name.rsplit('/', 1)[-1] != 'Town05':
                if actors.filter('vehicle.*'):
                    raise RuntimeError('Cannot change map while other vehicles exist')
                client.set_timeout(60.)
                client.load_world('Town05')
            print('NPC stack preflight: Town05 ready, no existing ego')
            return 0
        owned = [a for a in actors.filter('vehicle.*') if a.attributes.get('role_name', '').startswith('npc_validation_')]
        ids = {a.id for a in owned}
        for sensor in actors.filter('sensor.other.collision'):
            if sensor.parent and sensor.parent.id in ids:
                sensor.stop()
                sensor.destroy()
        for actor in owned:
            actor.destroy()
        print('NPC scene cleaned:', sorted(ids))
        return 0
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = Validation(args)
    def interrupted(*_):
        raise KeyboardInterrupt
    signal.signal(signal.SIGINT, interrupted)
    signal.signal(signal.SIGTERM, interrupted)
    try:
        node.run()
    except (Exception, KeyboardInterrupt) as error:
        node.report.update(status='FAILED', error=repr(error))
        print(repr(error), flush=True)
    finally:
        node.close()
        node.destroy_node()
        rclpy.shutdown()
    return 0 if node.report['status'] == 'SUCCESS' else 2


if __name__ == '__main__':
    raise SystemExit(main())
