"""Deterministic three-slot scene, surveyed before spawning and verified afterwards.

All public poses/boxes use ROS map coordinates. No world ticking or ego control
is hidden here: callers provide a step callback appropriate to their tick owner.
"""
from collections import deque
import copy
import math

import numpy as np

from .hybrid_astar_parking import rectangle_clearance, rectangle_corners, wrap


ROLES = ('parking_static_left', 'parking_static_right')
MODEL = 'vehicle.lincoln.mkz_2020'


def snapshot_ready(world, allow_bootstrap_tick=False):
    """A newly connected client has an empty actor cache until its first frame.

    Live Stock worlds supply their own ticks. Explicit standalone/cleanup
    commands may bootstrap a paused world once, then inspect/refuse its actors
    before sending controls or spawning anything.
    """
    if world.get_snapshot().frame:
        return
    try:
        world.wait_for_tick(1.)
    except RuntimeError:
        if not allow_bootstrap_tick:
            raise RuntimeError('No CARLA snapshot: start/recover the existing tick owner')
        world.tick()
    if not world.get_snapshot().frame:
        raise RuntimeError('CARLA actor inventory is not initialized')


def offset_pose(pose, longitudinal=0., lateral=0.):
    p = dict(pose)
    c, s = math.cos(p['yaw']), math.sin(p['yaw'])
    p['x'] += longitudinal*c-lateral*s
    p['y'] += longitudinal*s+lateral*c
    return p


def pose_box(pose, dimensions, offset=0.):
    p = offset_pose(pose, longitudinal=offset)
    return (p['x'], p['y'], p['yaw'], dimensions['length']/2, dimensions['width']/2)


def actor_box(actor):
    t, b = actor.get_transform(), actor.bounding_box
    p = t.transform(b.location)
    return (p.x, -p.y, wrap(-math.radians(t.rotation.yaw+b.rotation.yaw)), b.extent.x, b.extent.y)


def actor_pose(actor):
    t = actor.get_transform()
    return dict(x=t.location.x, y=-t.location.y, z=t.location.z,
                yaw=wrap(-math.radians(t.rotation.yaw)))


def static_boxes(survey):
    return [(float(c[0]), float(-c[1]), -math.atan2(axes[0][1], axes[0][0]),
             float(half[0]), float(half[1]))
            for c, axes, half, low, high, _ in survey.obstacles if high > .3 and low < 1.85]


class LotSurface:
    """Measured connected non-road surface around the original surveyed goal.

    Cell centres and all final slot samples must lie on ground/terrain, not on
    sidewalks, roofs or driving lanes. Static boxes cut the component at walls.
    Bounds limit the *search*, not the definition of valid parking ground.
    """
    def __init__(self, survey, origin, resolution=.5):
        self.survey, self.origin, self.resolution = survey, origin, resolution
        self.cells = set()
        self.bounds = (-7., 38., -17., 17.)
        boxes = static_boxes(survey)
        # Rasterise actual static boxes without thousands of scalar SAT calls.
        centers = np.array([b[:2] for b in boxes])
        angles = np.array([b[2] for b in boxes])
        axes = np.stack((np.column_stack((np.cos(angles), np.sin(angles))),
                         np.column_stack((-np.sin(angles), np.cos(angles)))), axis=1)
        half = np.array([b[3:] for b in boxes])
        valid = set()
        for i in range(round(self.bounds[0]/resolution), round(self.bounds[1]/resolution)+1):
            for j in range(round(self.bounds[2]/resolution), round(self.bounds[3]/resolution)+1):
                p = offset_pose(origin, i*resolution, j*resolution)
                delta = np.array([p['x'], p['y']])-centers
                local = np.abs(np.einsum('nij,nj->ni', axes, delta))
                if np.any(np.all(local <= half+resolution*.71, axis=1)):
                    continue
                hit = survey.ground(p['x'], -p['y'], origin['z'])
                if not hit or hit[1] not in ('Terrain', 'Ground') or abs(hit[0]-origin['z']) > .22:
                    continue
                if survey.map.get_waypoint(survey.carla.Location(p['x'], -p['y'], hit[0]),
                        project_to_road=False, lane_type=survey.carla.LaneType.Driving):
                    continue
                valid.add((i, j))
        if (0, 0) not in valid:
            raise RuntimeError('Original surveyed lot seed is not free ground')
        queue = deque([(0, 0)])
        self.cells.add((0, 0))
        while queue:
            i, j = queue.popleft()
            for neighbor in ((i-1, j), (i+1, j), (i, j-1), (i, j+1)):
                if neighbor in valid and neighbor not in self.cells:
                    self.cells.add(neighbor)
                    queue.append(neighbor)

    def contains(self, x, y):
        dx, dy = x-self.origin['x'], y-self.origin['y']
        c, s = math.cos(self.origin['yaw']), math.sin(self.origin['yaw'])
        return (round((dx*c+dy*s)/self.resolution),
                round((-dx*s+dy*c)/self.resolution)) in self.cells

    def contains_box(self, box):
        # Include interior samples as well as all four corners.
        for a in np.linspace(-box[3], box[3], math.ceil(2*box[3]/.25)+1):
            for b in np.linspace(-box[4], box[4], math.ceil(2*box[4]/.25)+1):
                p = offset_pose(dict(x=box[0], y=box[1], yaw=box[2]), a, b)
                if not self.contains(p['x'], p['y']):
                    return False
        return True

    def record(self):
        edges = []
        h = self.resolution/2
        for i, j in sorted(self.cells):
            for di, dj, ends in ((-1, 0, ((-h, -h), (-h, h))),
                                 (1, 0, ((h, -h), (h, h))),
                                 (0, -1, ((-h, -h), (h, -h))),
                                 (0, 1, ((-h, h), (h, h)))):
                if (i+di, j+dj) not in self.cells:
                    edge = []
                    for a, b in ends:
                        p = offset_pose(self.origin, i*self.resolution+a, j*self.resolution+b)
                        edge.append([p['x'], p['y']])
                    edges.append(edge)
        return dict(origin=self.origin, resolution_m=self.resolution,
                    cells=[list(c) for c in sorted(self.cells)], boundary_edges=edges,
                    method='connected Terrain/Ground; static bbox, sidewalk and driving lane excluded')


def select_layout(survey, parking, dimensions, bbox_offset, surface):
    """Try the original goal first; then deterministic local-frame samples."""
    original = parking['goal_pose']
    slot_dims = parking['slot_dimensions_m']
    cache = {}
    obstacles = static_boxes(survey)
    original_checks = []
    spacings = (3., 2.9, 2.8, 3.1, 3.2, 3.3, 3.4, 3.5, 2.7)
    checked = 0

    def validate(p):
        key = (round(p['x'], 4), round(p['y'], 4))
        if key not in cache:
            slot = pose_box(p, slot_dims)
            hit = survey.ground(p['x'], -p['y'], original['z'])
            evidence = None
            if hit and surface.contains_box(slot):
                p = dict(p, z=hit[0])
                evidence = survey.footprint(p['x'], -p['y'], p['z'], -p['yaw'], lot=True,
                    length=slot_dims['length'], width=slot_dims['width'])
                if evidence:
                    evidence = dict(pose=p, surface=evidence)
            cache[key] = evidence
        return cache[key]

    offsets = [(0., 0.)]+sorted(
        [(float(a), float(b)) for a in np.arange(-3., 33.01, .5)
         for b in np.arange(-10., 10.01, .5) if (a, b) != (0., 0.)],
        key=lambda q: (math.hypot(*q), abs(q[1]), q))
    for longitudinal, lateral in offsets:
        target = offset_pose(original, longitudinal, lateral)
        valid_target = validate(target)
        if not valid_target:
            continue
        target = valid_target['pose']
        for spacing in spacings:
            checked += 1
            left, right = offset_pose(target, lateral=spacing), offset_pose(target, lateral=-spacing)
            lcheck, rcheck = validate(left), validate(right)
            if longitudinal == lateral == 0:
                original_checks.append(dict(spacing_m=spacing, left=bool(lcheck), right=bool(rcheck)))
            if not lcheck or not rcheck or spacing < slot_dims['width']:
                continue
            left, right = lcheck['pose'], rcheck['pose']
            body = {name: pose_box(p, dimensions, bbox_offset)
                    for name, p in (('target', target), ('left', left), ('right', right))}
            target_slot = pose_box(target, slot_dims)
            if any(rectangle_clearance(target_slot, body[side]) <= .15 for side in ('left', 'right')):
                continue
            minimum_static = min(rectangle_clearance(b, other) for b in body.values() for other in obstacles)
            if minimum_static < .15:
                continue
            # Keep the original entrance and its vehicle-width passage unoccupied.
            entrance = pose_box(parking['entrance_pose'], dict(length=6., width=2.8))
            if any(rectangle_clearance(entrance, body[side]) < .3 for side in ('left', 'right')):
                continue
            # A geometrically empty slot behind a wall is not an accessible
            # slot. Require room for the whole ego immediately before its open
            # mouth, aligned with the slot, not just an unoccupied centre.
            alignment = offset_pose(target, longitudinal=-(slot_dims['length']+dimensions['length'])/2-.3)
            aligned_box = pose_box(alignment, dict(length=dimensions['length']+.2, width=dimensions['width']+.2))
            if not surface.contains_box(aligned_box):
                continue
            if any(rectangle_clearance(aligned_box, other) < .1 for other in [*obstacles, body['left'], body['right']]):
                continue
            alignment_ground = survey.footprint(alignment['x'], -alignment['y'], alignment['z'],
                -alignment['yaw'], lot=True, length=dimensions['length']+.2, width=dimensions['width']+.2)
            if not alignment_ground:
                continue
            layout = {}
            for name, p, check in (('target', target, valid_target), ('left', left, lcheck), ('right', right, rcheck)):
                corners = rectangle_corners(pose_box(p, slot_dims))
                layout[name] = dict(pose=p, slot_boundary=[dict(x=float(x), y=float(y), z=p['z']) for x, y in corners],
                    ground_validation=check['surface'])
                if name != 'target':
                    layout[name].update(vehicle_model=MODEL, color='45,45,48' if name == 'left' else '220,220,220')
            layout.update(center_spacing_left_m=spacing, center_spacing_right_m=spacing,
                body_clearance_left_m=rectangle_clearance(body['target'], body['left']),
                body_clearance_right_m=rectangle_clearance(body['target'], body['right']),
                minimum_static_clearance_m=minimum_static,
                original_target_checks=original_checks, candidates_checked=checked,
                target_changed=math.hypot(longitudinal, lateral) > .001,
                local_offset_m=[longitudinal, lateral], slot_dimensions_m=slot_dims,
                slot_entry_alignment_pose=alignment, slot_entry_ground_validation=alignment_ground,
                vehicle_dimensions_m=dimensions, vehicle_bbox_offset_x_m=bbox_offset,
                planning_margin_m=.3,
                coordinate_frame='ROS map: longitudinal=(cos yaw,sin yaw), lateral=(-sin yaw,cos yaw)')
            return layout
    raise RuntimeError('No safe three-slot layout in the measured parking lot')


def apply_layout(parking, layout):
    result = copy.deepcopy(parking)
    result['goal_pose'] = layout['target']['pose']
    result['slot_boundary'] = layout['target']['slot_boundary']
    return result


def draw_layout(world, carla, layout, life_time=180.):
    for name, color in (('target', carla.Color(0, 255, 255)),
                        ('left', carla.Color(80, 160, 255)), ('right', carla.Color(255, 255, 255))):
        slot = layout[name]['slot_boundary']
        for a, b in zip(slot, slot[1:]+slot[:1]):
            world.debug.draw_line(carla.Location(a['x'], -a['y'], a['z']+.035),
                carla.Location(b['x'], -b['y'], b['z']+.035), thickness=.035, color=color, life_time=life_time)
        p = layout[name]['pose']
        world.debug.draw_string(carla.Location(p['x'], -p['y'], p['z']+1.8), name.upper(),
                                color=color, life_time=life_time)


class ParkingScene:
    def __init__(self, world, carla, layout, step):
        self.world, self.carla, self.layout, self.step = world, carla, layout, step
        self.actors = {}
        self.sensors = []
        self.collisions = []
        self.state = dict(actors={}, collisions=self.collisions)

    def spawn(self):
        stale = [a.id for a in self.world.get_actors().filter('vehicle.*') if a.attributes.get('role_name') in ROLES]
        if stale:
            raise RuntimeError(f'Existing parking scene {stale}; run scene-clean before the next mission')
        for name in ('left', 'right'):
            spec = self.layout[name]
            bp = self.world.get_blueprint_library().find(spec['vehicle_model'])
            bp.set_attribute('role_name', 'parking_static_'+name)
            if bp.has_attribute('color'):
                bp.set_attribute('color', spec['color'])
            p = spec['pose']
            actor = self.world.try_spawn_actor(bp, self.carla.Transform(
                self.carla.Location(p['x'], -p['y'], p['z']+.25),
                self.carla.Rotation(yaw=-math.degrees(p['yaw']))))
            if actor is None:
                raise RuntimeError(f'{name} parked vehicle spawn refused')
            self.actors[name] = actor
            actor.set_autopilot(False)
            actor.apply_control(self.carla.VehicleControl(throttle=0., brake=1., hand_brake=True))
            sensor = self.world.spawn_actor(self.world.get_blueprint_library().find('sensor.other.collision'),
                                           self.carla.Transform(), attach_to=actor)
            sensor.listen(lambda e, side=name: self.collisions.append(dict(side=side, frame=e.frame,
                other_id=e.other_actor.id, other_type=e.other_actor.type_id, impulse=e.normal_impulse.length())))
            self.sensors.append(sensor)
        for _ in range(50):
            self.step()
        initial = {name: actor_pose(actor) for name, actor in self.actors.items()}
        for _ in range(20):
            self.step()
        for name, actor in self.actors.items():
            actual, expected = actor_pose(actor), self.layout[name]['pose']
            drift = math.dist([actual[k] for k in ('x', 'y')], [initial[name][k] for k in ('x', 'y')])
            error = math.hypot(actual['x']-expected['x'], actual['y']-expected['y'])
            yaw_error = abs(math.degrees(wrap(actual['yaw']-expected['yaw'])))
            b = actor.bounding_box
            dimensions = self.layout['vehicle_dimensions_m']
            if abs(2*b.extent.x-dimensions['length']) > .01 or abs(2*b.extent.y-dimensions['width']) > .01:
                raise RuntimeError('Blueprint bbox changed; repeat geometry survey')
            if drift > .02 or error > .05 or yaw_error > 1. or actor.get_velocity().length() > .02:
                raise RuntimeError(f'{name} did not settle centred in its slot')
            if abs(actor.get_transform().rotation.roll) > 3. or abs(actor.get_transform().rotation.pitch) > 3.:
                raise RuntimeError(f'{name} is not level on the parking ground')
            self.state['actors'][name] = dict(id=actor.id, model=actor.type_id, pose=actual,
                bbox=list(actor_box(actor)), drift_m=drift, position_error_m=error, yaw_error_deg=yaw_error,
                speed_mps=actor.get_velocity().length(), hand_brake=actor.get_control().hand_brake)
        if self.collisions:
            raise RuntimeError('Parked vehicle collision during settle')
        return self.state

    def boxes(self):
        return {name: actor_box(actor) for name, actor in self.actors.items()}

    def verify_unchanged(self):
        for name, actor in self.actors.items():
            old = self.state['actors'][name]['pose']
            p = actor_pose(actor)
            if math.hypot(p['x']-old['x'], p['y']-old['y']) > .03 or abs(wrap(p['yaw']-old['yaw'])) > .02:
                raise RuntimeError('Parked actor moved; collision map is stale')
        if self.collisions:
            raise RuntimeError('Parked vehicle collision sensor triggered')

    def close(self, keep=False):
        errors = []
        for actor in self.sensors+([] if keep else list(self.actors.values())):
            try:
                if not actor.is_alive:
                    continue
                if actor.type_id.startswith('sensor.'):
                    actor.stop()
                if not actor.destroy():
                    errors.append(f'Could not destroy actor {actor.id}')
            except RuntimeError as error:
                errors.append(str(error))
        self.state['kept'] = keep
        self.state['cleanup_errors'] = errors
        if errors:
            raise RuntimeError('; '.join(errors))
        self.sensors.clear()
        if not keep:
            self.actors.clear()


def clean_scene(world, include_fixture=True):
    """Destroy only our two role names and an explicitly retained fixture ego."""
    roles = set(ROLES) | ({'parking_mvp_fixture'} if include_fixture else set())
    actors = [a for a in world.get_actors().filter('vehicle.*') if a.attributes.get('role_name') in roles]
    if any(a.get_velocity().length() >= .05 for a in actors):
        raise RuntimeError('Refusing scene cleanup while a scene vehicle is moving')
    ids = []
    for actor in actors:
        if not actor.destroy():
            raise RuntimeError(f'Could not destroy scene actor {actor.id}')
        ids.append(actor.id)
    return ids
