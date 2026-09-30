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
    def __init__(self, boxes, bounds, vehicle, goal, slot_length=5.8, slot_width=2.8):
        self.vehicle, self.bounds, self.goal = vehicle, bounds, goal
        self.boxes = list(boxes)
        c, s = math.cos(goal[2]), math.sin(goal[2])
        # Goal heading points into the slot, so its +longitudinal end is closed.
        for lateral in (-slot_width / 2, slot_width / 2):
            self.boxes.append((goal[0]-lateral*s, goal[1]+lateral*c,
                               goal[2], slot_length/2, .025))
        self.boxes.append((goal[0]+slot_length/2*c, goal[1]+slot_length/2*s,
                           goal[2], .025, slot_width/2))
        b = np.asarray(self.boxes, dtype=float).reshape((-1, 5))
        self.centers = b[:, :2]
        self.half = b[:, 3:5]
        self.axes = np.stack((np.column_stack((np.cos(b[:, 2]), np.sin(b[:, 2]))),
                              np.column_stack((-np.sin(b[:, 2]), np.cos(b[:, 2])))), axis=1)
        self.radii = np.linalg.norm(self.half, axis=1)
        self.checks = 0

    def free(self, state):
        self.checks += 1
        x, y, yaw = state[:3]
        v = self.vehicle
        c, s = math.cos(yaw), math.sin(yaw)
        center = np.array([x+v.bbox_offset*c, y+v.bbox_offset*s])
        axes = np.array([[c, s], [-s, c]])
        half = np.array([v.length/2+v.margin, v.width/2+v.margin])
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


class HybridAStar:
    def __init__(self, collision_map, resolution=.4, yaw_resolution=math.radians(5)):
        self.map, self.vehicle = collision_map, collision_map.vehicle
        self.resolution, self.yaw_resolution = resolution, yaw_resolution
        self.stats = {}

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
                if np.min(lengths) < 0:
                    continue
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
                if self.map.path_free(path):
                    return path
        distance = float(np.linalg.norm(b[:2]-a[:2]))
        if distance < .01:
            return [list(goal[:3])+[direction]] if abs(wrap(a[2]-b[2])) < .01 else None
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
            if self.map.path_free(path):
                return path[1:]
        return None

    def plan(self, start, goal, timeout=30., max_nodes=60000):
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
            for direction in (1, -1):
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
                    heuristic += 1.5*abs(wrap(end[2]-goal[2]))
                    heapq.heappush(frontier, (score+1.5*heuristic, next(counter), len(nodes)-1))
        raise RuntimeError(f'Hybrid A* could not find a collision-free path ({expanded} expansions)')


def split_directions(path):
    segments = []
    for p in path:
        if not segments or p[3] != segments[-1][-1][3]:
            previous = segments[-1][-1] if segments else None
            segments.append([])
            if previous is not None:
                segments[-1].append(list(previous[:3])+[p[3]])
        segments[-1].append(p)
    # A start direction marker does not itself require a physical segment.
    return [segment for segment in segments if len(segment) > 1]
