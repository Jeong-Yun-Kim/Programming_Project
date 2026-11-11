"""
Presentation-only CARLA worker: owned sensors, cached reads and debug primitives.

All RPCs are off the ROS and pygame threads. There is no tick, world setting,
spectator, traffic-light, vehicle or environment-object mutation here.
"""

import math
import threading
import time

from project_support.hybrid_astar_parking import rectangle_clearance
from project_support.npc_scenario import bumper_gap
from project_support.traffic_signal_mapping import project


class OwnedSensors:
    """Explicit ownership ledger; destruction never enumerates world actors."""

    def __init__(self):
        self.sensors = []

    def add(self, sensor):
        if sensor.type_id not in ('sensor.camera.rgb', 'sensor.other.collision'):
            raise ValueError('Only HUD-created RGB/collision sensors may be registered')
        self.sensors.append(sensor)
        return sensor

    def release(self, sensor):
        if sensor not in self.sensors:
            raise ValueError('Cannot destroy an actor not owned by this HUD')
        try:
            sensor.stop()
        except RuntimeError:
            pass
        if not sensor.is_alive or sensor.destroy():
            self.sensors.remove(sensor)

    def close(self):
        errors = []
        for sensor in list(self.sensors):
            try:
                self.release(sensor)
            except RuntimeError as exc:
                errors.append(str(exc))
        if self.sensors:
            errors.append(f'Unreleased HUD sensors: {[s.id for s in self.sensors]}')
        return errors


class LatestFrame:
    """One slot, no unbounded camera queue and no pixel conversion in callback."""

    def __init__(self):
        self.lock = threading.Lock()
        self.frame = None

    def put(self, frame):
        with self.lock:
            self.frame = (time.monotonic(), frame)

    def get(self):
        with self.lock:
            return self.frame

    def clear(self):
        with self.lock:
            self.frame = None


def actor_box(actor):
    """Reject expired/degenerate streamed actors before clearance geometry."""
    try:
        transform, box = actor.get_transform(), actor.bounding_box
    except RuntimeError:
        return None
    center = transform.transform(box.location)
    result = (center.x, -center.y, -math.radians(transform.rotation.yaw + box.rotation.yaw),
              box.extent.x, box.extent.y)
    if not all(math.isfinite(v) for v in result) or min(result[3:]) <= 1e-6:
        return None
    return result


class CarlaViewer(threading.Thread):
    """Own only its two optional sensors; the existing interface owns simulation."""

    VIEWS = ('CHASE', 'HIGH CHASE', 'SIDE', 'TOP')

    def __init__(self, config, data, log=print, carla_api=None):
        super().__init__(name='demo-hud-carla')
        self.config, self.data, self.log = config, data, log
        self.api = carla_api
        self.stop_event = threading.Event()
        self.lock = threading.Lock()
        self.frames = LatestFrame()
        self.owned = OwnedSensors()
        self.client = self.world = self.ego = self.camera = None
        self.view = self.active_view = 0
        self.overlay = config['world_overlay']['enabled']
        self.view_data = {}
        self.collision_count = None
        self.collision_generation = 0
        self.last_frame = None
        self.connection_probe = None
        self.last_frame_wall = 0.0
        self.last_inventory = self.last_overlay = self.last_warning = 0.0
        self.vehicles = []
        self.cleanup_errors = []

    def submit(self, snapshot):
        with self.lock:
            self.view_data = snapshot

    def next_view(self):
        with self.lock:
            self.view = (self.view + 1) % len(self.VIEWS)

    def toggle_overlay(self):
        with self.lock:
            self.overlay = not self.overlay

    def transform(self, view):
        c, api = self.config['camera'], self.api
        transforms = ((c['x'], 0, c['z'], c['pitch'], 0),
                      (-10, 0, 6, -22, 0), (-1, -7, 2.8, -12, 80),
                      (0, 0, 22, -90, 0))
        x, y, z, pitch, yaw = transforms[view]
        return api.Transform(api.Location(x=x, y=y, z=z),
                             api.Rotation(pitch=pitch, yaw=yaw))

    def spawn_camera(self, view):
        if self.camera is not None:
            self.owned.release(self.camera)
            if self.camera in self.owned.sensors:
                raise RuntimeError('Previous HUD camera could not be removed')
        self.camera = None
        self.frames.clear()
        bp = self.world.get_blueprint_library().find('sensor.camera.rgb')
        postprocess = str(self.config['camera'].get('postprocess', True)).lower()
        attributes = {
            'image_size_x': self.config['camera']['width'],
            'image_size_y': self.config['camera']['height'],
            'fov': self.config['camera']['fov'],
            'sensor_tick': self.config['camera']['sensor_tick'],
            'role_name': 'demo_hud_rgb',
            'enable_postprocess_effects': postprocess,
        }
        for key, value in attributes.items():
            bp.set_attribute(key, str(value))
        # Retain tone mapping without cinematic glow obscuring debug geometry.
        for key in ('bloom_intensity', 'lens_flare_intensity', 'motion_blur_intensity'):
            if bp.has_attribute(key):
                bp.set_attribute(key, '0.0')
        camera = self.owned.add(self.world.spawn_actor(
            bp, self.transform(view), attach_to=self.ego,
            attachment_type=self.api.AttachmentType.Rigid))
        self.camera = camera
        # Guard queued callbacks from a previous camera after a view change.
        camera.listen(lambda image: self.frames.put(image) if self.camera is camera else None)
        self.active_view = view

    def collision(self, generation):
        with self.lock:
            if generation == self.collision_generation and self.collision_count is not None:
                self.collision_count += 1

    def switch_view(self, view):
        """Move only the owned RGB sensor; avoid GPU allocation on each F3."""
        if self.camera not in self.owned.sensors or self.camera.type_id != 'sensor.camera.rgb':
            raise RuntimeError('View changes require the HUD-owned RGB sensor')
        self.camera.set_transform(self.transform(view))
        self.frames.clear()
        self.active_view = view

    def connect(self):
        c = self.config['camera']
        if self.client is None:
            self.client = self.api.Client(c['host'], c['port'])
            self.client.set_timeout(c.get('rpc_timeout_s', 0.5))
        world = self.client.get_world()
        snapshot = world.get_snapshot()
        probe = (world.id, snapshot.frame)
        previous, self.connection_probe = self.connection_probe, probe
        if not snapshot.frame or previous is None or probe == previous:
            raise RuntimeError('Waiting for existing CARLA interface ticks')
        vehicles = list(world.get_actors().filter('vehicle.*'))
        egos = [a for a in vehicles if a.attributes.get('role_name') == c['role_name']]
        if len(egos) != 1:
            raise RuntimeError(f'Waiting for exactly one {c["role_name"]}; found {len(egos)}')
        self.world, self.ego, self.vehicles = world, egos[0], vehicles
        self.spawn_camera(self.view)
        if c['collision_sensor']:
            bp = world.get_blueprint_library().find('sensor.other.collision')
            bp.set_attribute('role_name', 'demo_hud_collision')
            sensor = self.owned.add(
                world.spawn_actor(
                    bp,
                    self.api.Transform(),
                    attach_to=self.ego))
            with self.lock:
                self.collision_count = 0
                generation = self.collision_generation
            sensor.listen(lambda event: self.collision(generation))
        self.log(f'Demo HUD attached to {self.ego.type_id} ({self.ego.id}); view only')

    def disconnect(self):
        self.camera = None
        with self.lock:
            self.collision_generation += 1
            self.collision_count = None
        self.cleanup_errors = self.owned.close()
        self.world = self.ego = None
        self.frames.clear()
        self.last_frame = None

    def observe(self, view_data):
        snap = self.world.get_snapshot()
        if snap.frame != self.last_frame:
            self.last_frame, self.last_frame_wall = snap.frame, time.monotonic()
            self.connection_probe = (self.world.id, snap.frame)
        if time.monotonic() - self.last_frame_wall > self.config['hud']['stale_s']:
            raise RuntimeError('CARLA stream stopped; waiting for the existing tick owner')
        actor = snap.find(self.ego.id)
        if actor is None:
            raise RuntimeError('Ego disappeared')
        transform = actor.get_transform()
        pose = (transform.location.x, -transform.location.y, -math.radians(transform.rotation.yaw))
        control = self.ego.get_control()  # streamed gear feedback, never a command
        gear = 'R' if control.gear < 0 else 'D' if control.gear > 0 else 'N'
        route = view_data.get('route', [])
        front = lead_gap = None
        others, boxes = [], []
        for vehicle in self.vehicles:
            if vehicle.id == self.ego.id or not vehicle.is_alive:
                continue
            box = actor_box(vehicle)
            if box is not None and math.hypot(box[0] - pose[0], box[1] - pose[1]) < 100:
                others.append(vehicle)
                boxes.append(box)
        if route:
            front = max(project({'x': v.x, 'y': -v.y}, route)['s_m'] for v in
                        self.ego.bounding_box.get_world_vertices(transform))
            leads = [a for a in others if a.attributes.get('role_name') == 'npc_validation_lead']
            if len(leads) == 1:
                try:
                    lead_pose = leads[0].get_location()
                    hit = project({'x': lead_pose.x, 'y': -lead_pose.y}, route)
                    if hit['error_m'] < 3.2:
                        gap = bumper_gap(self.ego, leads[0], route)
                        if leads[0].is_alive and actor_box(leads[0]) is not None:
                            lead_gap = gap
                except RuntimeError:
                    pass  # NPC owner may remove its actor between streamed reads.
        ego_box = actor_box(self.ego)
        if ego_box is None:
            raise RuntimeError('Ego bounding box unavailable')
        minimum = min((rectangle_clearance(ego_box, b) for b in boxes), default=None)
        with self.lock:
            collisions = self.collision_count
        self.data.carla({'epoch': (self.world.id,
                                   self.ego.id),
                         'pose': pose,
                         'gear': gear,
                         'front_s': front,
                         'lead_gap': lead_gap,
                         'min_gap': minimum,
                         'npc_poses': [list(b[:3]) for b in boxes],
                         'collisions': collisions})
        return others

    def draw_overlay(self, view, others):
        """Short-lived sparse primitives only; no persistent world debug state."""
        api, debug, cfg = self.api, self.world.debug, self.config['world_overlay']
        life = cfg['lifetime_s']
        colors = {'route': (0, 100, 20), 'trajectory': (0, 50, 180),
                  'signals': (180, 0, 0), 'parking': (140, 100, 0), 'npc': (100, 0, 150)}
        origin = self.ego.get_location()

        def location(p):
            return api.Location(x=float(p['x']), y=-float(p['y']), z=float(p.get('z', 0)) + 0.25)

        def lines(points, kind, closed=False):
            if len(points) < 2:
                return
            stride = max(1, math.ceil((len(points) - 1) / cfg['max_segments']))
            points = list(points[::stride]) + [points[-1]]
            if closed:
                points.append(points[0])
            for a, b in zip(points, points[1:]):
                if self.stop_event.is_set():
                    return
                a, b = location(a), location(b)
                if min(a.distance(origin), b.distance(origin)) > cfg['radius_m']:
                    continue
                debug.draw_line(a, b, thickness=0.055, color=api.Color(*colors[kind]),
                                life_time=life, persistent_lines=False)

        if cfg['route']:
            lines(view.get('route', []), 'route')
        if cfg['trajectory']:
            lines(view.get('trajectory', []), 'trajectory')
        if cfg['signals'] and view.get('route_name') == self.data.assets['candidate'].get('id'):
            for entry in self.data.assets['signals']:
                lines(entry['stop_line'], 'signals')
        if cfg['parking']:
            lines(view.get('parking_boundary', []), 'parking', closed=True)
            approach = view.get('parking_approach')
            if approach:
                end = dict(approach)
                end['x'] += 2 * math.cos(approach['yaw'])
                end['y'] += 2 * math.sin(approach['yaw'])
                lines([approach, end], 'parking')
            path = [{'x': p[0], 'y': p[1], 'z': 0.25} for p in view.get('parking_path', [])]
            lines(path, 'parking')
        if cfg['npc_boxes']:
            for actor in others[:16]:
                if self.stop_event.is_set():
                    return
                try:
                    transform, box = actor.get_transform(), actor.bounding_box
                except RuntimeError:
                    continue
                if min(box.extent.x, box.extent.y) <= 1e-6:
                    continue
                if transform.location.distance(origin) > cfg['radius_m']:
                    continue
                # Modify this local bbox copy only; never the actor.
                box.location = transform.transform(box.location)
                rotation = api.Rotation(pitch=transform.rotation.pitch + box.rotation.pitch,
                                        yaw=transform.rotation.yaw + box.rotation.yaw,
                                        roll=transform.rotation.roll + box.rotation.roll)
                debug.draw_box(box, rotation, thickness=0.04, color=api.Color(*colors['npc']),
                               life_time=life, persistent_lines=False)

    def run(self):
        try:
            if self.api is None:
                import carla
                self.api = carla
            while not self.stop_event.is_set():
                try:
                    if self.world is None:
                        # Retry failed destruction before allocating any new sensor.
                        if self.owned.sensors:
                            self.cleanup_errors = self.owned.close()
                            if self.owned.sensors:
                                raise RuntimeError('; '.join(self.cleanup_errors))
                        self.connect()
                    now = time.monotonic()
                    with self.lock:
                        view, enabled, view_data = self.view, self.overlay, self.view_data
                    if view != self.active_view:
                        self.switch_view(view)
                    if now - self.last_inventory >= 1:
                        if self.client.get_world().id != self.world.id or not self.ego.is_alive:
                            raise RuntimeError('World or ego changed; rediscovering')
                        self.vehicles = list(self.world.get_actors().filter('vehicle.*'))
                        self.last_inventory = now
                    others = self.observe(view_data)
                    if enabled and now - \
                            self.last_overlay >= self.config['world_overlay']['interval_s']:
                        self.draw_overlay(view_data, others)
                        self.last_overlay = now
                    self.stop_event.wait(0.1)
                except RuntimeError as exc:
                    if time.monotonic() - self.last_warning > 5:
                        self.log(f'Demo HUD: {exc}')
                        self.last_warning = time.monotonic()
                    # A slow read is not a new world/ego. Keep our sensors rather
                    # than forcing another GPU allocation while CARLA is busy.
                    transient = 'time-out' in str(exc).lower() or 'timeout' in str(exc).lower()
                    if not (transient and self.world is not None and self.camera is not None):
                        self.disconnect()
                    self.stop_event.wait(1.0)
        except Exception as exc:
            self.log(f'Demo HUD camera worker stopped: {exc}')
        finally:
            self.disconnect()
            for _ in range(2):
                if not self.owned.sensors:
                    break
                self.cleanup_errors = self.owned.close()
            if self.cleanup_errors:
                self.log('HUD sensor cleanup failed: ' + '; '.join(self.cleanup_errors))

    def close(self):
        self.stop_event.set()
        if self.ident is not None:
            self.join()
