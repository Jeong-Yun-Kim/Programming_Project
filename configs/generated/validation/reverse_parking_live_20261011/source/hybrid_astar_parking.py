"""Small Hybrid A* for the surveyed Town05 parking area (ROS map coordinates).

Public states are vehicle-origin [x, y, yaw, direction]. Propagation uses the
rear axle, measured vehicle footprint, signed motion, and swept collision tests.
"""
from dataclasses import dataclass
import heapq
import itertools
import math
import time

import numpy as np


def wrap(angle):
    return math.atan2(math.sin(angle), math.cos(angle))


def rectangle_corners(box):
    """Corners of the same oriented rectangle representation used by CollisionMap."""
    x, y, yaw, hx, hy = box
    c, s = math.cos(yaw), math.sin(yaw)
    return np.array([(x+a*c-b*s, y+a*s+b*c)
                     for a, b in ((-hx, -hy), (hx, -hy), (hx, hy), (-hx, hy))])


def rectangle_clearance(a, b):
    """Euclidean body-to-body distance; SAT overlap/touch returns zero."""
    pa, pb = rectangle_corners(a), rectangle_corners(b)
    separated = False
    for yaw in (a[2], b[2]):
        for axis in ((math.cos(yaw), math.sin(yaw)), (-math.sin(yaw), math.cos(yaw))):
            aa, bb = pa @ axis, pb @ axis
            separated |= aa.max() < bb.min() or bb.max() < aa.min()
    if not separated:
        return 0.
    distance = math.inf
    for points, polygon in ((pa, pb), (pb, pa)):
        for p, q in zip(polygon, np.roll(polygon, -1, axis=0)):
            d = q-p
            t = np.clip((points-p) @ d / float(d @ d), 0., 1.)
            distance = min(distance, float(np.linalg.norm(points-(p+t[:, None]*d), axis=1).min()))
    return distance


def vehicle_box(state, vehicle, margin=0.):
    x, y, yaw = state[:3]
    return (x+vehicle.bbox_offset*math.cos(yaw), y+vehicle.bbox_offset*math.sin(yaw),
            yaw, vehicle.length/2+margin, vehicle.width/2+margin)


def swept_path_clearance(path, vehicle, obstacles, collision_map=None, spacing=.025):
    """Densify by maximum body-corner travel, including rotation at segment ends.

    Report conservative clearance lower bounds between samples (distance is
    Lipschitz in body motion), separately from discrete collision sensor events.
    Body dimensions are uninflated; CollisionMap retains its planning margin.
    """
    if not path or spacing <= 0:
        raise ValueError('Nonempty path and positive swept spacing required')
    minimum = {name: math.inf for name in obstacles}
    radius = math.hypot(vehicle.length/2, vehicle.width/2)+abs(vehicle.bbox_offset)
    samples = [list(path[0][:3])]
    for a, b in zip(path, path[1:]):
        turn = wrap(b[2]-a[2])
        motion = math.dist(a[:2], b[:2])+radius*abs(turn)
        count = max(1, math.ceil(motion/spacing))
        for i in range(1, count+1):
            u = i/count
            samples.append([a[0]+u*(b[0]-a[0]), a[1]+u*(b[1]-a[1]), wrap(a[2]+u*turn)])
    for state in samples:
        if collision_map is not None and not collision_map.free(state):
            raise RuntimeError('Dense swept footprint violates collision map')
        body = vehicle_box(state, vehicle)
        for name, obstacle in obstacles.items():
            minimum[name] = min(minimum[name], rectangle_clearance(body, obstacle))
    lower = {name: max(0., value-spacing/2) for name, value in minimum.items()}
    if any(value <= 0 for value in lower.values()):
        raise RuntimeError('Swept footprint has no certified parked-car clearance')
    return dict(samples=len(samples), max_corner_step_m=spacing,
                sampled_clearance_m=minimum, conservative_clearance_m=lower)


@dataclass
class Vehicle:
    wheelbase: float = 2.8605
    length: float = 4.89238166809082
    width: float = 1.8367133140563965
    rear_offset: float = 1.45
    bbox_offset: float = 0.0
    max_steer: float = 0.55
    margin: float = 0.10


class CollisionMap:
    """Oriented static boxes; surveyed slot side/back edges are finite walls.

    Each obstacle is (center_x, center_y, yaw, half_length, half_width).
    Slot entry remains open. Area bounds constrain the complete footprint.
    """
    def __init__(self, boxes, bounds, vehicle, goal, slot_length=5.8, slot_width=2.8,
                 slot_yaw=None):
        self.vehicle, self.bounds, self.goal = vehicle, bounds, goal
        # The slot's inward axis is geometry, independent of vehicle heading.
        self.slot_pose = [goal[0], goal[1], goal[2] if slot_yaw is None else slot_yaw]
        self.slot_length, self.slot_width = slot_length, slot_width
        self.boxes = list(boxes)
        c, s = math.cos(self.slot_pose[2]), math.sin(self.slot_pose[2])
        # +longitudinal is closed, even when the vehicle backs into the slot.
        for lateral in (-slot_width / 2, slot_width / 2):
            self.boxes.append((goal[0]-lateral*s, goal[1]+lateral*c,
                               self.slot_pose[2], slot_length/2, .025))
        self.boxes.append((goal[0]+slot_length/2*c, goal[1]+slot_length/2*s,
                           self.slot_pose[2], .025, slot_width/2))
        b = np.asarray(self.boxes, dtype=float).reshape((-1, 5))
        self.centers = b[:, :2]
        self.half = b[:, 3:5]
        self.axes = np.stack((np.column_stack((np.cos(b[:, 2]), np.sin(b[:, 2]))),
                              np.column_stack((-np.sin(b[:, 2]), np.cos(b[:, 2])))), axis=1)
        self.radii = np.linalg.norm(self.half, axis=1)
        self.checks = 0

    def in_slot(self, state):
        """Require the complete measured body inside the finite slot polygon."""
        corners = rectangle_corners(vehicle_box(state, self.vehicle))
        yaw = self.slot_pose[2]
        axes = np.array([[math.cos(yaw), math.sin(yaw)], [-math.sin(yaw), math.cos(yaw)]])
        local = (corners-np.array(self.slot_pose[:2])) @ axes.T
        return bool(np.all(np.abs(local) <= [self.slot_length/2, self.slot_width/2]))

    def free(self, state, extra_margin=0.):
        self.checks += 1
        x, y, yaw = state[:3]
        v = self.vehicle
        c, s = math.cos(yaw), math.sin(yaw)
        center = np.array([x+v.bbox_offset*c, y+v.bbox_offset*s])
        axes = np.array([[c, s], [-s, c]])
        half = np.array([v.length/2+v.margin+extra_margin, v.width/2+v.margin+extra_margin])
        extent = np.abs(axes).T @ half
        lo_x, hi_x, lo_y, hi_y = self.bounds
        if (center[0]-extent[0] < lo_x or center[0]+extent[0] > hi_x
                or center[1]-extent[1] < lo_y or center[1]+extent[1] > hi_y):
            return False
        delta = self.centers-center
        near = np.sum(delta*delta, axis=1) <= (self.radii+np.linalg.norm(half))**2
        if not np.any(near):
            return True
        delta, oa, oh = delta[near], self.axes[near], self.half[near]
        overlap = np.ones(len(delta), dtype=bool)
        for axis in axes:
            overlap &= (np.abs(delta @ axis) <= np.sum(half*np.abs(axes @ axis))
                        + np.sum(oh*np.abs(oa @ axis), axis=1))
        for i in (0, 1):
            axis = oa[:, i, :]
            overlap &= (np.abs(np.sum(delta*axis, axis=1)) <= oh[:, i]
                        + np.sum(half*np.abs(axis @ axes.T), axis=1))
        return not np.any(overlap)

    def path_free(self, path):
        return all(self.free(state) for state in path)

    def edge_free(self, start, end, resolution=.025):
        """Conservatively certify the entire interpolated body sweep by SAT.

        An inflated midpoint box encloses every intermediate footprint. Only
        tight passages require subdivision; an unresolved interval is rejected.
        """
        turn = wrap(end[2]-start[2])
        middle = [(start[0]+end[0])/2, (start[1]+end[1])/2, wrap(start[2]+turn/2)]
        v = self.vehicle
        radius = math.hypot(v.length/2+v.margin, v.width/2+v.margin)+abs(v.bbox_offset)
        motion = math.dist(start[:2], end[:2])+radius*abs(turn)
        if self.free(middle, extra_margin=motion/2+1e-9):
            return True
        if motion <= resolution:
            return False
        return self.edge_free(start, middle, resolution) and self.edge_free(middle, end, resolution)


class HybridAStar:
    def __init__(self, collision_map, resolution=.4, yaw_resolution=math.radians(5), swept=False,
                 heading_weight=1.5):
        self.map, self.vehicle = collision_map, collision_map.vehicle
        self.resolution, self.yaw_resolution = resolution, yaw_resolution
        self.stats = {}
        self.swept = swept
        if not math.isfinite(heading_weight) or heading_weight < 0:
            raise ValueError('Heading heuristic weight must be finite and nonnegative')
        self.heading_weight = heading_weight

    def path_valid(self, path):
        return self.map.path_free(path) and (not self.swept or all(
            self.map.edge_free(a, b) for a, b in zip(path, path[1:])))

    def axle(self, state):
        x, y, yaw = state[:3]
        d = self.vehicle.rear_offset
        return np.array([x-d*math.cos(yaw), y-d*math.sin(yaw), yaw])

    def origin(self, axle, direction):
        x, y, yaw = axle
        d = self.vehicle.rear_offset
        return [float(x+d*math.cos(yaw)), float(y+d*math.sin(yaw)), wrap(yaw), direction]

    def key(self, state):
        return (round(state[0]/self.resolution), round(state[1]/self.resolution),
                round(wrap(state[2])/self.yaw_resolution), int(state[3]))

    def primitive(self, state, direction, steer, length=.8):
        a = self.axle(state)
        curvature = math.tan(steer)/self.vehicle.wheelbase
        path = []
        for _ in range(5):
            ds = direction*length/5
            yaw = a[2]+ds*curvature
            if abs(curvature) < 1e-9:
                a[:2] += ds*np.array([math.cos(a[2]), math.sin(a[2])])
            else:
                a[0] += (math.sin(yaw)-math.sin(a[2]))/curvature
                a[1] += (-math.cos(yaw)+math.cos(a[2]))/curvature
            a[2] = wrap(yaw)
            p = self.origin(a, direction)
            if not self.map.free(p):
                return None
            if self.swept and not self.map.edge_free(path[-1] if path else state, p):
                return None
            path.append(p)
        return path

    def connect(self, start, goal, direction):
        """Exact endpoint analytic expansion, checked for curvature and collision."""
        a, b = self.axle(start), self.axle(goal)
        # Straight-arc-straight is especially useful at a narrow slot: it
        # finishes heading alignment before the body enters the finite walls.
        turn = wrap(b[2]-a[2])
        if .02 < abs(turn) < math.pi-.02:
            matrix = direction*np.array([[math.cos(a[2]), math.cos(b[2])],
                                          [math.sin(a[2]), math.sin(b[2])]])
            minimum_radius = self.vehicle.wheelbase/math.tan(self.vehicle.max_steer)
            for multiplier in (1., 1.15, 1.35, 1.7, 2.2, 3.):
                curvature = math.copysign(1./(minimum_radius*multiplier), turn*direction)
                arc_delta = np.array([(math.sin(b[2])-math.sin(a[2]))/curvature,
                                      (-math.cos(b[2])+math.cos(a[2]))/curvature])
                lengths = np.linalg.solve(matrix, b[:2]-a[:2]-arc_delta)
                if np.min(lengths) < -1e-8:
                    continue
                lengths = np.maximum(lengths, 0.)
                current = a.copy()
                path = []
                for length, k in ((lengths[0], 0.), (abs(turn/curvature), curvature), (lengths[1], 0.)):
                    count = max(1, math.ceil(length/.1))
                    ds = direction*length/count
                    for _ in range(count):
                        yaw = current[2]+ds*k
                        if k == 0:
                            current[:2] += ds*np.array([math.cos(current[2]), math.sin(current[2])])
                        else:
                            current[0] += (math.sin(yaw)-math.sin(current[2]))/k
                            current[1] += (-math.cos(yaw)+math.cos(current[2]))/k
                        current[2] = wrap(yaw)
                        path.append(self.origin(current, direction))
                if self.path_valid([start, *path]):
                    return path
        distance = float(np.linalg.norm(b[:2]-a[:2]))
        if distance < .01:
            target = list(goal[:3])+[direction]
            return [target] if abs(wrap(a[2]-b[2])) < .01 and self.path_valid([start, target]) else None
        delta = b[:2]-a[:2]
        if np.dot(delta, direction*np.array([math.cos(a[2]), math.sin(a[2])])) < -.1:
            return None
        for factor in (.4, .55, .7, .3, .85):
            p0, p3 = a[:2], b[:2]
            p1 = p0+direction*factor*distance*np.array([math.cos(a[2]), math.sin(a[2])])
            p2 = p3-direction*factor*distance*np.array([math.cos(b[2]), math.sin(b[2])])
            count = max(12, math.ceil((np.linalg.norm(p1-p0)+np.linalg.norm(p2-p1)
                                      + np.linalg.norm(p3-p2))/.10))
            t = np.linspace(0, 1, count+1)[:, None]
            points = (1-t)**3*p0+3*(1-t)**2*t*p1+3*(1-t)*t*t*p2+t**3*p3
            velocity = 3*(1-t)**2*(p1-p0)+6*(1-t)*t*(p2-p1)+3*t*t*(p3-p2)
            accel = 6*(1-t)*(p2-2*p1+p0)+6*t*(p3-2*p2+p1)
            norm = np.linalg.norm(velocity, axis=1)
            curvature = np.abs(velocity[:, 0]*accel[:, 1]-velocity[:, 1]*accel[:, 0]) / np.maximum(norm, 1e-9)**3
            if np.min(norm) < .01 or np.max(curvature) > math.tan(self.vehicle.max_steer)/self.vehicle.wheelbase:
                continue
            headings = np.arctan2(direction*velocity[:, 1], direction*velocity[:, 0])
            path = [self.origin([p[0], p[1], yaw], direction) for p, yaw in zip(points, headings)]
            if self.path_valid(path):
                return path[1:]
        return None

    def plan(self, start, goal, timeout=30., max_nodes=60000, goal_direction=None,
             directions=(1, -1)):
        if goal_direction not in (None, -1, 1):
            raise ValueError('Goal direction must be +1 or -1')
        if not directions or any(d not in (-1, 1) for d in directions):
            raise ValueError('Search directions must be +1 or -1')
        start = list(start[:3])+[int(start[3]) if len(start) > 3 else 1]
        if not self.map.free(start):
            raise ValueError('Actual start footprint collides with a static box/area boundary')
        if not self.map.free(goal):
            raise ValueError('Goal footprint does not fit the measured slot/static boxes')
        began = time.monotonic()
        counter = itertools.count()
        nodes = [(start, -1, [start], 0., 0.)]
        frontier = [(0., next(counter), 0)]
        costs = {self.key(start): 0.}
        expanded = 0
        while frontier and expanded < max_nodes and time.monotonic()-began < timeout:
            _, _, index = heapq.heappop(frontier)
            state, parent, segment, cost, previous_steer = nodes[index]
            if cost > costs.get(self.key(state), math.inf)+1e-9:
                continue
            expanded += 1
            distance = math.hypot(state[0]-goal[0], state[1]-goal[1])
            if expanded == 1 or expanded % 8 == 0 or distance < 4:
                for direction in (int(state[3]), -int(state[3])):
                    if direction not in directions:
                        continue
                    if goal_direction is not None and direction != goal_direction:
                        continue
                    tail = self.connect(state, goal, direction)
                    if tail is not None:
                        chunks = [tail]
                        cursor = index
                        while cursor >= 0:
                            _, cursor_parent, seg, _, _ = nodes[cursor]
                            chunks.append(seg)
                            cursor = cursor_parent
                        result = [point for seg in reversed(chunks) for point in seg]
                        self.stats = dict(expanded=expanded, elapsed_s=time.monotonic()-began,
                                          collision_checks=self.map.checks, states=len(result))
                        return result
            for direction in directions:
                for steer in np.linspace(-self.vehicle.max_steer, self.vehicle.max_steer, 7):
                    path = self.primitive(state, direction, float(steer))
                    if path is None:
                        continue
                    end = path[-1]
                    score = cost+.8*(1. if direction > 0 else 1.3)
                    score += 2.5*(direction != state[3])+.15*abs(steer)+.2*abs(steer-previous_steer)
                    key = self.key(end)
                    if score >= costs.get(key, math.inf):
                        continue
                    costs[key] = score
                    nodes.append((end, index, path, score, float(steer)))
                    heuristic = math.hypot(end[0]-goal[0], end[1]-goal[1])
                    heuristic += self.heading_weight*abs(wrap(end[2]-goal[2]))
                    heapq.heappush(frontier, (score+1.5*heuristic, next(counter), len(nodes)-1))
        raise RuntimeError(f'Hybrid A* could not find a collision-free path ({expanded} expansions)')


def split_directions(path):
    segments = []
    for p in path:
        if len(p) != 4 or p[3] not in (-1, 1) or not all(math.isfinite(v) for v in p):
            raise ValueError('Expected finite [x, y, body yaw, direction (+1/-1)] samples')
        if not segments or p[3] != segments[-1][-1][3]:
            previous = segments[-1][-1] if segments else None
            segments.append([])
            if previous is not None:
                segments[-1].append(list(previous[:3])+[p[3]])
        segments[-1].append(p)
    # A start direction marker does not itself require a physical segment.
    return [segment for segment in segments if any(
        math.dist(a[:2], b[:2]) > 1e-9 for a, b in zip(segment, segment[1:]))]


def path_metadata(path):
    """Small reference layer; cusp pose belongs to both adjacent segments.

    Direction labels the incoming motion to a sample. Yaw is always body yaw;
    a reverse segment's desired signed speed is negative without changing yaw.
    """
    segments = split_directions(path)
    samples, descriptions, cusps = [], [], []
    for sid, segment in enumerate(segments):
        direction = int(segment[-1][3])
        descriptions.append(dict(segment_id=sid, direction=direction,
            length_m=sum(math.dist(a[:2], b[:2]) for a, b in zip(segment, segment[1:])),
            start_pose=list(segment[0][:3]), end_pose=list(segment[-1][:3])))
        for index, p in enumerate(segment):
            at_end = index == len(segment)-1
            cusp = (at_end and sid < len(segments)-1) or (index == 0 and sid > 0)
            samples.append(dict(x=p[0], y=p[1], yaw=p[2], direction=direction,
                segment_id=sid, is_stop=at_end or cusp, is_cusp=cusp,
                is_final_goal=at_end and sid == len(segments)-1))
        if sid < len(segments)-1:
            cusps.append(dict(pose=list(segment[-1][:3]), from_segment=sid,
                to_segment=sid+1, from_direction=direction,
                to_direction=int(segments[sid+1][-1][3])))
    return dict(reference_point='CARLA actor origin in ROS map', yaw='physical body heading',
                segments=descriptions, directions=[s['direction'] for s in descriptions],
                cusps=cusps, samples=samples)
