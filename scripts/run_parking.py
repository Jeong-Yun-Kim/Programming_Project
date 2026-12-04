#!/usr/bin/env python3
"""Measured-geometry parking MVP: isolated live fixtures, then Stock handoff."""
import argparse
import csv
import hashlib
from dataclasses import asdict, replace
from datetime import datetime, timezone
import json
import math
import os
from pathlib import Path
import signal
import sys
import time

import numpy as np
import yaml

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT/'ros2_ws/src/project_support'))
from full_mission_parking import ParkingSurvey
from validate_full_mission_route import barrier_ray
from project_support.hybrid_astar_parking import CollisionMap, HybridAStar, Vehicle, wrap
from project_support.hybrid_astar_parking import path_metadata, swept_path_clearance
from project_support.parking_control import ParkingFollower, motion_evidence
from project_support.parking_maneuver import apply_maneuver, plan_maneuver, reverse_region_free
from project_support.parking_scene import ParkingScene, apply_layout, draw_layout, snapshot_ready
from project_support.parking_speed import ParkingSpeedProfile, speed_evidence  # noqa: E402
from project_support.reference_adapters import parking_reference  # noqa: E402
from project_support.reference_trajectory import FinalGoal  # noqa: E402


def pose(actor):
    transform = actor.get_transform()
    return [transform.location.x, -transform.location.y,
            wrap(-math.radians(transform.rotation.yaw))]


def point(p):
    return [p['x'], p['y'], p['yaw']]


class Barriers:
    """Reuse validation's collision rays to snapshot/verify temporary visibility."""
    def __init__(self, world, carla, identifiers):
        self.world, self.carla = world, carla
        self.objects = [o for o in world.get_environment_objects(carla.CityObjectLabel.Any)
                        if o.id in identifiers]
        if {o.id for o in self.objects} != set(identifiers):
            raise RuntimeError('Required surveyed barrier IDs are missing')
        self.original = {o.id: bool(barrier_ray(world, carla, o)) for o in self.objects}
        self.changed = False

    def open(self):
        self.changed = True
        self.world.enable_environment_objects({o.id for o in self.objects}, False)
        self.verify({o.id: False for o in self.objects}, 'Barrier open verification failed')

    def verify(self, expected, reason):
        # Environment-object commands may become visible on a later server
        # frame. Keep the exact collision-ray condition and bounded timeout;
        # the existing CARLA owner advances simulation, never this helper.
        deadline = time.monotonic()+3.
        while True:
            if all(bool(barrier_ray(self.world, self.carla, o)) == expected[o.id]
                   for o in self.objects):
                return
            if time.monotonic() >= deadline:
                raise RuntimeError(reason)
            try:
                self.world.wait_for_tick(.2)
            except RuntimeError:
                pass

    def restore(self):
        if self.changed:
            for enabled in (True, False):
                ids = {key for key, value in self.original.items() if value == enabled}
                if ids:
                    self.world.enable_environment_objects(ids, enabled)
            self.verify(self.original, 'Barrier restore verification failed')
            self.changed = False


def collision_map(world, carla, ego, vehicle, parking, barriers):
    survey = ParkingSurvey(world, world.get_map(), carla,
                           dict(length=vehicle.length, width=vehicle.width, height=1.490),
                           model_open_barriers=False)
    # Reuse surveyed bbox inventory, excluding only this vehicle and the two
    # explicitly managed barriers. Other barriers/static parked cars remain.
    center = ego.get_transform().transform(ego.bounding_box.location)
    barrier_centers = [(o.bounding_box.location.x, o.bounding_box.location.y) for o in barriers.objects]
    goal, start = point(parking['goal_pose']), point(parking['approach_pose'])
    bounds = (min(goal[0], start[0])-8, max(goal[0], start[0])+7,
              min(goal[1], start[1])-7, max(goal[1], start[1])+7)
    boxes = []
    static_vehicle_boxes = {}
    for c, axes, half, low, high, label in survey.obstacles:
        # Modern get_level_bbs(Car) also contains the live ego, in addition
        # to ParkingSurvey's actor inventory. Exclude only its measured box.
        if (label in ('actor', 'Car', 'Vehicles')
                and math.hypot(c[0]-center.x, c[1]-center.y) < .01
                and abs(2*half[0]-vehicle.length) < .01
                and abs(2*half[1]-vehicle.width) < .01):
            continue
        if any(math.hypot(c[0]-x, c[1]-y) < .1 for x, y in barrier_centers):
            continue
        if high <= .25 or low >= 1.85:
            continue
        radius = math.hypot(*half)
        if (c[0]+radius < bounds[0] or c[0]-radius > bounds[1]
                or -c[1]+radius < bounds[2] or -c[1]-radius > bounds[3]):
            continue
        boxes.append((float(c[0]), float(-c[1]),
                      -math.atan2(axes[0][1], axes[0][0]), float(half[0]), float(half[1])))
        if label in ('Vehicles', 'Car', 'Truck', 'Bus', 'Train', 'Motorcycle', 'Bicycle'):
            static_vehicle_boxes[f'{label}_{len(boxes)-1}'] = boxes[-1]
    grid = CollisionMap(boxes, bounds, vehicle, goal,
                        parking['slot_dimensions_m']['length'], parking['slot_dimensions_m']['width'],
                        slot_yaw=parking.get('slot_inward_yaw'))
    grid.static_vehicle_boxes = static_vehicle_boxes
    return grid


def draw(world, carla, path, parking, life_time=240.):
    for a, b in zip(path, path[1:]):
        color = carla.Color(20, 255, 40) if b[3] > 0 else carla.Color(255, 30, 30)
        world.debug.draw_line(carla.Location(a[0], -a[1], .45), carla.Location(b[0], -b[1], .45),
                              thickness=.04, color=color, life_time=life_time)
    slot = parking['slot_boundary']
    for a, b in zip(slot, slot[1:]+slot[:1]):
        world.debug.draw_line(carla.Location(a['x'], -a['y'], .45), carla.Location(b['x'], -b['y'], .45),
                              thickness=.06, color=carla.Color(0, 255, 255), life_time=life_time)
    goal = parking['goal_pose']
    world.debug.draw_string(carla.Location(goal['x'], -goal['y'], 1.5), 'PARKING GOAL',
                            color=carla.Color(0, 255, 255), life_time=life_time)


def capture_scene(world, carla, layout, step, folder):
    """Actual simulator evidence, with the existing sole tick/control owner."""
    import queue
    p = layout['target']['pose']
    bp = world.get_blueprint_library().find('sensor.camera.rgb')
    bp.set_attribute('image_size_x', '1280')
    bp.set_attribute('image_size_y', '960')
    bp.set_attribute('fov', '75')
    # Debug line emissives otherwise bloom over the actual vehicle outlines.
    for name in ('bloom_intensity', 'lens_flare_intensity', 'motion_blur_intensity'):
        if bp.has_attribute(name):
            bp.set_attribute(name, '0.0')
    for name, dx, dy, height in (('overhead', 0., 0., 8.), ('oblique', 8., 7., 4.)):
        location = carla.Location(p['x']+dx, -p['y']+dy, p['z']+height)
        rotation = carla.Rotation(pitch=-math.degrees(math.atan2(height-.7, math.hypot(dx, dy))),
                                  yaw=math.degrees(math.atan2(-dy, -dx)) if dx or dy else 90.)
        camera = None
        frames = queue.Queue()
        try:
            camera = world.spawn_actor(bp, carla.Transform(location, rotation))
            camera.listen(frames.put)
            for _ in range(12):
                step()
            frame = frames.get(timeout=8.)
            while not frames.empty():
                frame = frames.get_nowait()
            frame.save_to_disk(str(folder/f'parking_scene_{name}.png'))
        finally:
            if camera:
                camera.stop()
                camera.destroy()


class RosOwner:
    """Parking sends requests to the existing interface's sole CARLA writer."""
    def __init__(self):
        import rclpy
        from autoware_vehicle_msgs.msg import Engage
        from rclpy.qos import QoSProfile, DurabilityPolicy
        from rclpy.signals import SignalHandlerOptions
        from std_msgs.msg import Float64MultiArray, String
        from std_srvs.srv import SetBool
        self.rclpy, self.Engage, self.Command, self.SetBool = rclpy, Engage, Float64MultiArray, SetBool
        # Keep DDS alive until braking, ownership release and restore finish.
        rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
        self.node = rclpy.create_node('full_mission_parking')
        self.client = self.node.create_client(SetBool, '/carla/parking_mode')
        self.pub = self.node.create_publisher(Float64MultiArray, '/carla/parking/control', 1)
        self.engage = self.node.create_publisher(Engage, '/autoware/engage', 10)
        self.gate = True
        self.gate_wall = 0.
        self.road_success = False
        self.road_failed = False
        self.road_csv = None
        self.owned = False
        self.lease = None
        self.sub = self.node.create_subscription(Engage, '/api/autoware/get/engage', self.on_gate,
            QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.ack = self.node.create_subscription(String, '/experiment/logger_ack', self.on_ack,
            QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.status = self.node.create_publisher(String, '/parking/status',
            QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.String = String

    def on_gate(self, msg):
        self.gate, self.gate_wall = msg.engage, time.monotonic()

    def on_ack(self, msg):
        data = json.loads(msg.data)
        if data.get('command') == 'finish':
            self.road_success = data.get('status') == 'success'
            self.road_failed = not self.road_success
            self.road_csv = data.get('csv')

    def road_cleaned_up(self):
        if not self.road_success or not self.road_csv:
            return False
        metadata = Path(self.road_csv).with_suffix('.json')
        try:
            return json.loads(metadata.read_text()).get('cleanup_success', False)
        except (OSError, ValueError):
            return False

    def spin(self):
        self.rclpy.spin_once(self.node, timeout_sec=0.)

    def publish_state(self, state):
        self.status.publish(self.String(data=state))
        print(state, flush=True)

    def request(self, enabled, timeout=8.):
        if not self.client.wait_for_service(timeout_sec=timeout):
            raise RuntimeError('Missing /carla/parking_mode; apply parking interface patch and restart stack')
        future = self.client.call_async(self.SetBool.Request(data=enabled))
        deadline = time.monotonic()+timeout
        while not future.done() and time.monotonic() < deadline:
            if enabled:
                self.engage.publish(self.Engage(engage=False))
            self.rclpy.spin_once(self.node, timeout_sec=.02)
        if not future.done():
            raise RuntimeError('Parking ownership service timeout')
        response = future.result()
        if not response.success:
            raise RuntimeError(f'Parking ownership rejected: {response.message}')
        self.owned = enabled

    def send(self, command, *, created_wall=None, nmpc_input=None):
        self.engage.publish(self.Engage(engage=False))
        if self.lease:
            self.lease.send(command, created_wall=created_wall, nmpc_input=nmpc_input)
        else:
            self.pub.publish(self.Command(data=[float(v) for v in command]))
        self.spin()

    def close(self):
        if self.lease:
            self.lease.close()
            self.lease = None
        self.node.destroy_node()
        if self.rclpy.ok():
            self.rclpy.shutdown()


def adaptive_handoff_admission():
    """
    Require the current full-identity adaptive shadow PASS (integrated handoff only).

    Reuses the road runner's gate, imported lazily so the standalone parking
    scope does not depend on the road runner or context analysis; an adaptive
    handoff is admitted by, and bound to, the full scope.
    """
    from nmpc_source_identity import source_identity
    from run_nmpc_active import adaptive_admission
    return adaptive_admission(source_identity(ROOT, 'full'))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('mode', choices=('plan', 'drive', 'handoff'))
    parser.add_argument('--fixture', action='store_true', help='Own temporary MKZ; never drive an existing road ego')
    parser.add_argument('--load-town05', action='store_true', help='Initialize an empty server for isolated A/B tests')
    parser.add_argument('--reverse-fixture-m', type=float, default=0., help='Test reverse from this distance beyond goal')
    parser.add_argument('--timeout', type=float, default=240.)
    parser.add_argument('--host', default='127.0.0.1')
    parser.add_argument('--port', type=int, default=2000)
    parser.add_argument('--output-dir', type=Path, default=ROOT/'results/parking')
    parser.add_argument('--scene-config', type=Path, help='Opt-in measured three-slot scene; preserves the original MVP default')
    parser.add_argument('--maneuver-config', type=Path, help='Explicit reverse body goal and inside-lot maneuver; requires its measured scene')
    parser.add_argument('--keep-parking-scene', action='store_true', help='Retain both parked cars and ego after successful PARKED; scene-clean removes fixtures')
    parser.add_argument('--parking-controller-mode', default='parking_follower',
                        choices=('parking_follower', 'nmpc_parking_shadow', 'nmpc_parking_active'))
    parser.add_argument('--parking-active-through', type=int, choices=range(4), default=3)
    parser.add_argument('--parking-prerequisite', type=Path)
    args = parser.parse_args()
    weight_mode, adaptive_shadow, shadow_proof = 'fixed', False, None
    if args.parking_controller_mode != 'parking_follower':
        # Checked before CARLA import: ParkingRuntime reads the same variables.
        from nmpc_parking_validation import weight_request
        try:
            weight_mode, adaptive_shadow = weight_request(os.environ)
        except ValueError as error:
            parser.error(str(error))
        if weight_mode == 'adaptive':
            if args.mode != 'handoff' or args.parking_controller_mode != 'nmpc_parking_active':
                parser.error('Adaptive parking weights are admitted only in the integrated '
                             'active handoff; standalone parking runs fixed actual weights')
            try:
                shadow_proof = adaptive_handoff_admission()
            except RuntimeError as error:
                parser.error(str(error))
    if args.parking_controller_mode == 'nmpc_parking_active':
        from nmpc_parking_validation import require_prerequisite
        require_prerequisite(ROOT, args.parking_active_through, args.parking_prerequisite,
                             full_mission=args.mode == 'handoff')
    if args.fixture and args.parking_controller_mode != 'parking_follower':
        parser.error('NMPC validation requires the existing sole CARLA interface owner')
    if args.mode == 'handoff' and args.fixture:
        parser.error('handoff uses the existing road ego')
    import carla
    saved = yaml.safe_load((ROOT/'configs/generated/validation/candidate_0136_verified/validation.yaml').read_text())
    parking = saved['candidate']['parking']
    layout = None
    if args.scene_config:
        document = yaml.safe_load(args.scene_config.read_text())
        if document.get('map') != 'Town05':
            parser.error('Scene configuration must describe Town05')
        layout = document['parking_scene']
        parking = apply_layout(parking, layout)
    elif args.keep_parking_scene:
        parser.error('--keep-parking-scene requires --scene-config')
    maneuver = None
    if args.maneuver_config:
        if not layout or args.reverse_fixture_m:
            parser.error('--maneuver-config requires the realistic scene and no reverse-only fixture offset')
        maneuver = yaml.safe_load(args.maneuver_config.read_text())
        if (ROOT/maneuver['scene_config']).resolve() != args.scene_config.resolve():
            parser.error('Maneuver scene_config must match the supplied measured scene')
        parking = apply_maneuver(parking, maneuver)
    speed_profile = ParkingSpeedProfile.from_config(maneuver)
    folder = args.output_dir/datetime.now(timezone.utc).strftime('%Y%m%dT%H%M%S_%fZ')
    folder.mkdir(parents=True, exist_ok=False)
    report = dict(PARKING_PATH='FAILED', PARKING_DRIVE='NOT_RUN', FULL_MISSION='NOT_RUN', mode=args.mode,
                  PARKING_FINAL_POSITION_ERROR=None, PARKING_FINAL_YAW_ERROR=None,
                  GEAR_CHANGES=[], COLLISIONS=[], barriers_restored=False,
                  geometry_source='configs/generated/validation/candidate_0136_verified/validation.yaml')
    source_files = [Path(__file__), Path(__file__).with_name('full_mission_parking.py')]
    source_files += [ROOT/'ros2_ws/src/project_support/project_support'/f'{name}.py'
        for name in ('hybrid_astar_parking', 'parking_control', 'parking_scene', 'parking_maneuver',
                     'parking_speed', 'reference_adapters', 'reference_trajectory')]
    source_files += [p for p in (args.scene_config, args.maneuver_config) if p]
    report['source_sha256'] = {str(p): hashlib.sha256(p.read_bytes()).hexdigest() for p in source_files}
    report['parking_speed_profile'] = asdict(speed_profile)
    if maneuver:
        report.update(maneuver_config=str(args.maneuver_config),
            goal_heading_status=maneuver['goal_heading_status'], slot_inward_yaw=parking['slot_inward_yaw'])
    world = ego = sensor = barriers = owner = original_settings = spectator = None
    scene = None
    samples = []
    collisions = report['COLLISIONS']
    follower = None
    nmpc_runtime = None
    def interrupt(signum, frame):
        raise KeyboardInterrupt(f'signal {signum}')
    signal.signal(signal.SIGTERM, interrupt)
    signal.signal(signal.SIGINT, interrupt)
    try:
        client = carla.Client(args.host, args.port)
        client.set_timeout(15.)
        world = client.get_world()
        snapshot_ready(world, allow_bootstrap_tick=args.fixture)
        if world.get_map().name.rsplit('/', 1)[-1] not in ('Town05', 'Town05_Opt'):
            if not args.load_town05 or not args.fixture or world.get_actors().filter('vehicle.*'):
                raise RuntimeError('Town05 required; use --fixture --load-town05 only on an empty server')
            client.set_timeout(60.)
            world = client.load_world('Town05')
            client.set_timeout(15.)
            snapshot_ready(world, allow_bootstrap_tick=True)
        report['world_id'] = world.id
        report['runtime'] = dict(map=world.get_map().name, server_version=client.get_server_version(),
            weather=str(world.get_weather()), control_owner='fixture' if args.fixture else 'existing_interface')
        if args.fixture:
            if world.get_actors().filter('vehicle.*'):
                raise RuntimeError('Isolated parking fixture requires no existing vehicles/controllers')
            original_settings = world.get_settings()
            settings = world.get_settings()
            settings.synchronous_mode, settings.fixed_delta_seconds = True, .05
            world.apply_settings(settings)
            bp = world.get_blueprint_library().find('vehicle.lincoln.mkz_2020')
            bp.set_attribute('role_name', 'parking_mvp_fixture')
            p = dict(parking['goal_pose'] if args.reverse_fixture_m else parking['approach_pose'])
            p['x'] += args.reverse_fixture_m*math.cos(p['yaw'])
            p['y'] += args.reverse_fixture_m*math.sin(p['yaw'])
            ego = world.try_spawn_actor(bp, carla.Transform(carla.Location(p['x'], -p['y'], p['z']+.35),
                                        carla.Rotation(yaw=-math.degrees(p['yaw']))))
            if ego is None:
                raise RuntimeError('Parking fixture spawn failed')
            ego.apply_control(carla.VehicleControl(brake=1.))
            for _ in range(40):
                world.tick()
        else:
            candidates = [a for a in world.get_actors().filter('vehicle.*') if a.attributes.get('role_name') == 'ego_vehicle']
            if len(candidates) != 1:
                raise RuntimeError('Expected exactly one Stock road ego')
            ego = candidates[0]
            owner = RosOwner()
            owner.publish_state('ROAD_DRIVING' if args.mode == 'handoff' else 'WAIT_STOP')
            stable = None
            deadline = time.monotonic()+args.timeout
            while time.monotonic() < deadline:
                owner.spin()
                snap = world.wait_for_tick(3.)
                p = pose(ego)
                near = math.hypot(p[0]-parking['approach_pose']['x'], p[1]-parking['approach_pose']['y']) <= 1.5
                aligned = abs(wrap(p[2]-parking['approach_pose']['yaw'])) <= .25
                stopped = ego.get_velocity().length() < .1
                if args.mode == 'handoff' and owner.road_failed:
                    raise RuntimeError('Stock road experiment failed; parking handoff refused')
                if args.mode != 'handoff':
                    owner.engage.publish(owner.Engage(engage=False))
                stable = (snap.timestamp.elapsed_seconds if stable is None else stable) if near and aligned and stopped else None
                # Let the existing manager finish and disengage before takeover.
                road_ready = args.mode != 'handoff' or owner.road_cleaned_up()
                if road_ready and stable is not None and snap.timestamp.elapsed_seconds-stable >= .5 and not owner.gate and time.monotonic()-owner.gate_wall < 1.:
                    report['handoff'] = dict(actual_pose=p, speed_mps=ego.get_velocity().length(),
                        stable_seconds=snap.timestamp.elapsed_seconds-stable, road_csv=owner.road_csv,
                        road_cleanup_complete=owner.road_cleaned_up())
                    break
            else:
                raise RuntimeError('Parking Approach handoff timed out')
            owner.request(True)
            if args.parking_controller_mode != 'parking_follower':
                report['parking_acquisition'] = dict(wall_time=time.time(),
                    road_nmpc_publishers=owner.node.count_publishers('/project/nmpc/active/control_cmd'),
                    parking_publishers=owner.node.count_publishers('/carla/parking/control'))
                if (report['parking_acquisition']['road_nmpc_publishers'] != 0
                        or report['parking_acquisition']['parking_publishers'] != 1):
                    raise RuntimeError('Road/parking handoff publication conflict')
            owner.publish_state('PARKING')
        box = ego.bounding_box
        report['vehicle_actor_id'] = ego.id
        physics = ego.get_physics_control()
        vehicle = Vehicle(length=2*box.extent.x, width=2*box.extent.y, bbox_offset=box.location.x)
        transform = ego.get_transform()
        inverse = np.asarray(transform.get_inverse_matrix())
        wheel_local = [inverse @ np.array([w.position.x/100, w.position.y/100, w.position.z/100, 1.]) for w in physics.wheels]
        if len(wheel_local) == 4:
            rear_x = sum(w[0] for w in wheel_local[2:])/2
            measured_wheelbase = sum(w[0] for w in wheel_local[:2])/2-rear_x
            if 2.5 < measured_wheelbase < 3.2 and -2. < rear_x < -.5:
                vehicle.rear_offset, vehicle.wheelbase = -float(rear_x), float(measured_wheelbase)
        max_angle = math.radians(max(w.max_steer_angle for w in physics.wheels))
        report['vehicle'] = asdict(vehicle)
        report['max_wheel_angle_rad'] = max_angle
        def stopped_step():
            direction = -1 if ego.get_control().gear < 0 else 1
            if args.fixture:
                ego.apply_control(carla.VehicleControl(brake=1., hand_brake=False,
                    reverse=direction < 0, gear=direction, manual_gear_shift=True))
                world.tick()
            else:
                owner.send([0., 1., 0., direction])
                world.wait_for_tick(3.)
        if layout:
            # The parked actors MUST exist before ParkingSurvey / CollisionMap.
            scene = ParkingScene(world, carla, layout, stopped_step)
            report['parking_scene'] = scene.state
            report['scene_config'] = str(args.scene_config)
            report['target_pose'] = parking['goal_pose']
            scene.spawn()
            draw_layout(world, carla, layout, life_time=240. if args.mode == 'plan' else 30.)
        barriers = Barriers(world, carla, parking['required_barrier_ids'])
        report['barrier_original_enabled'] = barriers.original
        if args.mode != 'plan':
            barriers.open()
        report['path_barrier_model'] = 'two required barriers open; all other obstacles retained'
        grid = collision_map(world, carla, ego, vehicle, parking, barriers)
        if scene:
            for side, actual_box in scene.boxes().items():
                if not any(np.allclose(actual_box, b, atol=1e-5) for b in grid.boxes):
                    raise RuntimeError(f'{side} actual parked actor missing from rebuilt collision map')
            report['scene_collision_map_actor_ids'] = [a.id for a in scene.actors.values()]
        start = pose(ego)+[1]
        goal = point(parking['goal_pose'])+[-1 if maneuver else 1]
        planning_grid = grid
        if scene:
            planning_vehicle = replace(vehicle, margin=layout.get('planning_margin_m', .3))
            planning_grid = CollisionMap(grid.boxes[:-3], grid.bounds, planning_vehicle, goal,
                parking['slot_dimensions_m']['length'], parking['slot_dimensions_m']['width'],
                slot_yaw=parking.get('slot_inward_yaw'))
            report['planning_margin_m'] = planning_vehicle.margin
            report['execution_margin_m'] = vehicle.margin
        planner = HybridAStar(planning_grid, swept=bool(scene))
        report['runtime']['fixed_delta_seconds'] = world.get_settings().fixed_delta_seconds
        # Keep the complete measured map even if planning rejects a start/goal.
        # This permits offline diagnosis without moving a vehicle or weakening
        # live collision checks.
        snapshot = dict(bounds=list(grid.bounds), boxes=grid.boxes, vehicle=asdict(vehicle),
            planning_margin_m=planning_grid.vehicle.margin, approach_actual=start,
            goal=parking['goal_pose'], slot_inward_yaw=grid.slot_pose[2],
            parked_actor_boxes=scene.boxes() if scene else {}, runtime=report['runtime'],
            static_vehicle_boxes=grid.static_vehicle_boxes)
        (folder/'collision_map.yaml').write_text(yaml.safe_dump(snapshot, sort_keys=False))
        print('PLANNING', start, '->', goal, 'boxes', len(grid.boxes), flush=True)
        path = plan_maneuver(planner, start, parking, maneuver, timeout=90. if scene else 40.)
        report.update(planner=planner.stats, actual_start_pose=start)
        metadata = path_metadata(path)
        report.update({key: metadata[key] for key in ('segments', 'directions', 'cusps')})
        (folder/'path.yaml').write_text(yaml.safe_dump(dict(coordinates='ROS map', path=path, **metadata), sort_keys=False))
        if not grid.path_free(path):
            raise RuntimeError('Independent sampled path collision check failed')
        if scene:
            clearance_obstacles = dict(grid.static_vehicle_boxes, **scene.boxes())
            report['swept_path'] = swept_path_clearance(path, vehicle, clearance_obstacles, planning_grid)
            report['minimum_clearance_m'] = min(report['swept_path']['conservative_clearance_m'].values())
            report['minimum_planned_clearance_m'] = report['minimum_clearance_m']
            report['minimum_clearance_basis'] = 'planned_swept_path'
            scene.verify_unchanged()
        report.update(PARKING_PATH='SUCCESS', planner=planner.stats, actual_start_pose=start,
                      path_collision_free=True, static_obstacle_count=len(grid.boxes))
        draw(world, carla, path, parking, life_time=30. if scene and args.mode != 'plan' else 240.)
        spectator = world.get_spectator().get_transform()
        view = layout['target']['pose'] if layout else dict(x=-61.5, y=65.)
        world.get_spectator().set_transform(carla.Transform(carla.Location(view['x'], -view['y'], 8. if scene else 33.), carla.Rotation(pitch=-90., yaw=90.)))
        print('PARKING_PATH: SUCCESS', planner.stats, flush=True)
        if args.mode != 'plan':
            report['PARKING_DRIVE'] = 'FAILED'
            sensor = world.spawn_actor(world.get_blueprint_library().find('sensor.other.collision'), carla.Transform(), attach_to=ego)
            sensor.listen(lambda e: collisions.append(dict(frame=e.frame, other_id=e.other_actor.id,
                other_type=e.other_actor.type_id, impulse=e.normal_impulse.length())))
            reference = parking_reference(
                path, trajectory_id=folder.name,
                final_goal=FinalGoal('parking_goal', *goal[:3]), profile=speed_profile, dt=None)
            (folder/'reference.json').write_text(json.dumps(
                {k: v for k, v in asdict(reference).items() if not k.startswith('_')}, indent=2))
            follower = ParkingFollower(path, vehicle, max_angle, profile=speed_profile)
            if args.parking_controller_mode != 'parking_follower':
                from nmpc_parking_runtime import ParkingRuntime
                context_pub = owner.node.create_publisher(
                    owner.String, '/project/nmpc/context', 10)
                nmpc_runtime = ParkingRuntime(ROOT, folder, args.parking_controller_mode,
                                              reference, max_angle,
                                              abs(float(wheel_local[0][1]-wheel_local[1][1])),
                                              planner)
                report['parking_controller_mode'] = args.parking_controller_mode
                report.update(weight_mode=weight_mode, adaptive_shadow=adaptive_shadow,
                              adaptive_shadow_proof=str(shadow_proof) if shadow_proof else None)
                if args.parking_controller_mode == 'nmpc_parking_active':
                    from nmpc_parking_lease import LeasePublisher
                    owner.lease = LeasePublisher(owner, folder)
                    report['active_through_segment'] = args.parking_active_through
            deadline, previous_log = time.monotonic()+args.timeout, 0.
            last_frame = -1
            while time.monotonic() < deadline:
                wall = time.monotonic()
                if args.fixture:
                    world.tick()
                    snap = world.get_snapshot()
                else:
                    owner.spin()
                    snap = world.wait_for_tick(3.)
                if snap.frame <= last_frame:
                    raise RuntimeError('Simulation frame reset/stalled')
                last_frame = snap.frame
                p = pose(ego)
                speed = ego.get_velocity().length()
                control = ego.get_control()
                if samples and control.gear != samples[-1]['actual_gear']:
                    if max(speed, samples[-1]['speed_mps']) >= .08 or samples[-1]['brake'] < .99:
                        raise RuntimeError('Actual gear changed without a brake-held standstill')
                if collisions:
                    raise RuntimeError('Collision sensor triggered')
                if scene and snap.frame % 10 == 0:
                    scene.verify_unchanged()
                if not grid.free(p):
                    raise RuntimeError('Measured vehicle footprint violated obstacle/slot boundary')
                if maneuver and control.gear < 0 and not reverse_region_free(p, vehicle, maneuver):
                    raise RuntimeError('Reverse vehicle footprint approached the non-traversable entrance curb')
                previous_phase, previous_segment = follower.phase, follower.segment
                command = follower.command(p, speed, control.gear, snap.timestamp.elapsed_seconds)
                if nmpc_runtime:
                    state_wall = time.monotonic()
                    if owner.lease:
                        owner.lease.observe(segment_id=follower.segment, phase=follower.phase,
                            reference_id=reference.trajectory_id, actual_gear=control.gear,
                            speed=speed, wall=state_wall)
                    velocity, acceleration = ego.get_velocity(), ego.get_acceleration()
                    signed_v = velocity.x*math.cos(p[2])-velocity.y*math.sin(p[2])
                    signed_a = acceleration.x*math.cos(p[2])-acceleration.y*math.sin(p[2])
                    from project_support.nmpc.parking import bicycle_steering
                    tire_angles = tuple(-math.radians(ego.get_wheel_steer_angle(w)) for w in
                        (carla.VehicleWheelLocation.FL_Wheel, carla.VehicleWheelLocation.FR_Wheel))
                    tire_delta = bicycle_steering(*tire_angles)
                    command = nmpc_runtime.update(state=(*p, signed_v),
                        previous_input=(signed_a, tire_delta), actual_gear=control.gear,
                        follower=follower, supervisor_command=command,
                        previous_phase=previous_phase, previous_segment=previous_segment,
                        sim_time=snap.timestamp.elapsed_seconds, state_wall=state_wall,
                        owned=bool(owner and owner.owned), tire_angles=tire_angles,
                        applied_command_input=owner.lease.previous_input() if owner.lease else None,
                        measured_planar_rates=(velocity.x, -velocity.y,
                                              -math.radians(ego.get_angular_velocity().z)))
                if args.fixture:
                    ego.apply_control(carla.VehicleControl(throttle=command[0], brake=command[1], steer=command[2],
                        reverse=command[3] < 0, gear=command[3], manual_gear_shift=True))
                else:
                    if nmpc_runtime:
                        context_pub.publish(owner.String(data=json.dumps(
                            nmpc_runtime.context_runtime.diagnostic, allow_nan=False)))
                    owner.send(command, created_wall=(nmpc_runtime.command_created_wall
                                                      if nmpc_runtime else None),
                               nmpc_input=nmpc_runtime.command_input if nmpc_runtime else None)
                goal_error = math.hypot(p[0]-goal[0], p[1]-goal[1])
                yaw_error = abs(math.degrees(wrap(p[2]-goal[2])))
                samples.append(dict(frame=snap.frame, time_s=snap.timestamp.elapsed_seconds,
                    x=p[0], y=p[1], yaw=p[2], speed_mps=speed, actual_gear=control.gear,
                    signed_speed_mps=ego.get_velocity().x*math.cos(p[2])-ego.get_velocity().y*math.sin(p[2]),
                    segment=follower.segment, phase=follower.phase,
                    target_signed_speed_mps=follower.target_signed_speed_mps,
                    throttle=command[0], brake=command[1], steer=command[2], requested_gear=command[3],
                    goal_error_m=goal_error, yaw_error_deg=yaw_error))
                if wall-previous_log > 2:
                    progress = f'{follower.phase} segment={follower.segment} v={speed:.3f} gear={control.gear} distance={goal_error:.3f} yaw={yaw_error:.2f}'
                    if nmpc_runtime:
                        nmpc_runtime.log.record(message=progress)
                    else:
                        print(progress, flush=True)
                    previous_log = wall
                if (args.parking_controller_mode == 'nmpc_parking_active'
                        and args.parking_active_through < 3
                        and follower.segment == args.parking_active_through+1
                        and follower.phase == 'SHIFT' and speed < .08):
                    # BRAKE -> SHIFT proves the original .3 s stable stop. This
                    # call still held the old actual gear; SHIFT has not run.
                    report.update(PARKING_STAGE='STOPPED_AT_CUSP', state='STAGED_STOP',
                        stage_stop_speed=speed, stage_stop_sim_time=snap.timestamp.elapsed_seconds,
                        stage_stop_segment=args.parking_active_through)
                    break
                if follower.done:
                    if not grid.in_slot(p):
                        raise RuntimeError('Final vehicle footprint is not contained in the target slot')
                    if owner and owner.lease:
                        if owner.lease.fault:
                            raise RuntimeError('Parking lease fault: '+owner.lease.fault)
                        # The unchanged supervisor has confirmed the final 1 s
                        # standstill. End movement publication before offline
                        # swept-clearance/scene evidence work; hold full brake.
                        owner.lease.close()
                        owner.lease = None
                        report['parking_control_release'] = dict(
                            reason='FINAL_HOLD_CONFIRMED', wall_time=time.time(),
                            sim_time=snap.timestamp.elapsed_seconds, speed_mps=speed,
                            actual_gear=control.gear)
                    measured_motion = motion_evidence(samples)
                    if any(max(event['speed_mps'], event['previous_speed_mps']) >= .08
                           or event['previous_brake'] < .99
                           for event in measured_motion['actual_gear_transitions']):
                        raise RuntimeError('Actual gear transition violated brake-held standstill')
                    if maneuver:
                        if any(measured_motion['segment_motion_distance_m'].get(i, 0.) <= .5
                               for i in range(len(follower.segments))):
                            raise RuntimeError('Required forward/reverse segment did not physically execute')
                        if not measured_motion['actual_reverse_movement_observed'] or not follower.gear_changes:
                            raise RuntimeError('Missing actual reverse motion or confirmed cusp gear change')
                    report.update(measured_motion)
                    if scene:
                        scene.verify_unchanged()
                        report['swept_drive'] = swept_path_clearance(
                            [[row['x'], row['y'], row['yaw']] for row in samples], vehicle, clearance_obstacles, grid)
                    if args.parking_controller_mode == 'nmpc_parking_active':
                        if (goal_error > .25 or yaw_error > 1. or speed > .05
                                or not scene or min(report['swept_drive']['conservative_clearance_m'].values()) <= .50):
                            raise RuntimeError('NMPC final precision/clearance acceptance failed')
                    report.update(PARKING_DRIVE='SUCCESS', PARKING_FINAL_POSITION_ERROR=goal_error,
                        PARKING_FINAL_YAW_ERROR=yaw_error, GEAR_CHANGES=follower.gear_changes,
                        final_speed_mps=speed, stable_goal_hold_s=snap.timestamp.elapsed_seconds-follower.goal_since,
                        final_slot_valid=True, state='PARKED')
                    if scene:
                        capture_scene(world, carla, layout, stopped_step, folder)
                    break
                if args.fixture:
                    time.sleep(max(0., .05-(time.monotonic()-wall)))
            else:
                raise RuntimeError('Parking drive timeout')
    except (Exception, KeyboardInterrupt) as error:
        report['error'] = f'{type(error).__name__}: {error}'
        print(report['error'], flush=True)
        if owner:
            owner.publish_state('PARKING_FAILED')
    finally:
        cleanup = []
        if owner and owner.lease:
            try:
                report['parking_lease_fault'] = owner.lease.fault
                owner.lease.close()
                owner.lease = None
            except Exception as error:
                cleanup.append(str(error))
        keep_scene = bool(scene and args.keep_parking_scene and report['PARKING_DRIVE'] == 'SUCCESS'
                          and not report.get('error') and not collisions)
        if ego is not None:
            try:
                direction = -1 if ego.get_control().gear < 0 else 1
                for _ in range(25):
                    if args.fixture:
                        ego.apply_control(carla.VehicleControl(brake=1., reverse=direction < 0, gear=direction, manual_gear_shift=True))
                        world.tick()
                    elif owner and owner.owned:
                        owner.send([0., 1., 0., direction])
                        world.wait_for_tick(3.)
                if owner and owner.owned:
                    if nmpc_runtime:
                        report['cleanup_stop'] = dict(
                            speed_mps=ego.get_velocity().length(),
                            actual_gear=ego.get_control().gear,
                            actual_brake=ego.get_control().brake,
                            wall_time=time.time())
                    owner.request(False)
            except Exception as error:
                cleanup.append(str(error))
        if sensor:
            try:
                sensor.stop()
                sensor.destroy()
            except Exception as error:
                cleanup.append(str(error))
        if scene:
            if scene.collisions:
                collisions.extend(scene.collisions)
            if collisions:
                keep_scene = False
            try:
                scene.verify_unchanged() if scene.state['actors'] else None
                scene.close(keep=keep_scene and not cleanup)
            except Exception as error:
                cleanup.append(str(error))
                keep_scene = False
                try:
                    scene.close()
                except Exception as close_error:
                    cleanup.append(str(close_error))
        if args.fixture and ego is not None and not (keep_scene and not cleanup):
            try:
                ego.destroy()
            except Exception as error:
                cleanup.append(str(error))
        if barriers:
            try:
                barriers.restore()
                report['barriers_restored'] = True
            except Exception as error:
                cleanup.append(str(error))
        if original_settings:
            try:
                world.apply_settings(original_settings)
            except Exception as error:
                cleanup.append(str(error))
        if spectator and world and not keep_scene:
            try:
                world.get_spectator().set_transform(spectator)
            except Exception as error:
                cleanup.append(str(error))
        if owner:
            try:
                if args.mode != 'plan':
                    owner.publish_state('PARKED' if report['PARKING_DRIVE'] == 'SUCCESS'
                        and not cleanup and not collisions and not report.get('error') else 'PARKING_FAILED')
                owner.close()
            except Exception as error:
                cleanup.append(str(error))
        if keep_scene and cleanup:
            try:
                scene.close()
                if args.fixture and ego is not None and ego.is_alive:
                    ego.destroy()
            except Exception as error:
                cleanup.append(str(error))
            keep_scene = False
        if samples:
            if nmpc_runtime and scene and 'swept_drive' not in report:
                report['swept_drive'] = swept_path_clearance(
                    [[row['x'], row['y'], row['yaw']] for row in samples], vehicle, clearance_obstacles, grid)
            with (folder/'telemetry.csv').open('w', newline='') as stream:
                writer = csv.DictWriter(stream, fieldnames=list(samples[0]))
                writer.writeheader()
                writer.writerows(samples)
            report['PARKING_FINAL_POSITION_ERROR'] = samples[-1]['goal_error_m']
            report['PARKING_FINAL_YAW_ERROR'] = samples[-1]['yaw_error_deg']
            report['speed_metrics'] = speed_evidence(samples)
            report['GEAR_CHANGES'] = follower.gear_changes
            report['gear_requests'] = follower.gear_requests
            report.update(motion_evidence(samples))
            report['final_speed_mps'] = samples[-1]['speed_mps']
            report['max_forward_speed_mps'] = max((r['speed_mps'] for r in samples if r['actual_gear'] > 0), default=0.)
            report['max_reverse_speed_mps'] = max((r['speed_mps'] for r in samples if r['actual_gear'] < 0), default=0.)
        if 'swept_drive' in report:
            report['minimum_clearance_m'] = min(report['swept_drive']['conservative_clearance_m'].values())
            report['minimum_clearance_basis'] = 'measured_swept_drive'
        report['cleanup_errors'] = cleanup
        if nmpc_runtime:
            try:
                report['nmpc'] = nmpc_runtime.close()
            except Exception as error:
                cleanup.append(str(error))
        report['collision_count'] = len(collisions)
        report['scene_kept'] = keep_scene and not cleanup
        if cleanup or collisions or report.get('error'):
            report['PARKING_DRIVE'] = 'FAILED'
        (folder/'result.yaml').write_text(yaml.safe_dump(report, sort_keys=False))
        print(yaml.safe_dump(report, sort_keys=False), flush=True)
        print('RESULT', folder/'result.yaml', flush=True)
    return 0 if (not report.get('error') and not cleanup and not collisions
                 and report['PARKING_PATH'] == 'SUCCESS'
                 and (args.mode == 'plan' or report['PARKING_DRIVE'] == 'SUCCESS'
                      or report.get('PARKING_STAGE') == 'STOPPED_AT_CUSP')) else 2


if __name__ == '__main__':
    raise SystemExit(main())
