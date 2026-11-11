"""
Detached presentation snapshots and baseline-compatible numerical definitions.

No ROS/CARLA imports or side effects. Unknown and stale observations stay missing.
The evaluation filter is mirrored (not changed) from analyze_experiment.py;
parity tests compare it with that evaluator, including gaps and delayed samples.
"""

from collections import deque
import copy
import math
from pathlib import Path
import threading
import time

import numpy as np
from project_support.traffic_signal_mapping import project
import yaml


def yaw_of(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y),
                      1 - 2 * (q.y * q.y + q.z * q.z))


def wrap(angle):
    return math.atan2(math.sin(angle), math.cos(angle))


def tracking(pose, trajectory):
    """Nearest POINT and reference-frame signed errors, exactly as baseline_logger."""
    if not trajectory:
        return {}
    x, y, yaw = pose[:3]
    ref = min(trajectory, key=lambda p: (x - p['x'])**2 + (y - p['y'])**2)
    return {
        'cte': -math.sin(ref['yaw']) * (x - ref['x']) + math.cos(ref['yaw']) * (y - ref['y']),
        'yaw_error': wrap(yaw - ref['yaw']), 'target': ref['speed'],
    }


def progress(pose, path):
    """Clamped polyline projection, not distance travelled or waypoint count."""
    if not path or pose is None:
        return None
    length = sum(math.hypot(b['x'] - a['x'], b['y'] - a['y'])
                 for a, b in zip(path, path[1:]))
    if length < 1e-9:
        return None
    hit = project({'x': pose[0], 'y': pose[1]}, path)
    return {'s': hit['s_m'], 'total': length,
            'ratio': hit['s_m'] / length, 'error': hit['error_m']}


def resolve_phase(parking=None, event=None, engaged=None, signal_near=False,
                  lead_near=False, approach_near=False):
    """Return (phase, state, inferred); never infer PARKED from zero speed."""
    event = event or {}
    if parking == 'PARKING_FAILED' or event.get('status') == 'failed':
        return 'FAILED', 'FAILED', False
    if parking == 'PARKED':
        return 'PARKED', 'COMPLETE', False
    if parking == 'PARKING':
        return 'PARKING', 'RUNNING', False
    if parking == 'WAIT_STOP':
        return 'PARKING APPROACH', 'WAIT STOP', False
    running = engaged is True
    if running:
        if approach_near and parking == 'ROAD_DRIVING':
            return 'PARKING APPROACH', 'RUNNING', True
        if signal_near:
            return 'SIGNAL', 'RUNNING', True
        if lead_near:
            return 'NPC FOLLOW', 'RUNNING', True
        return 'ROAD', 'RUNNING', True
    if event.get('command') == 'finish':
        return '--', 'ROAD COMPLETE' if event.get('status') == 'success' else '--', False
    if event.get('command') == 'begin':
        return 'READY', 'PREPARING', False
    return '--', 'DISENGAGED' if engaged is False else '--', False


def evaluated_motion(samples, origin):
    """
    Apply the evaluator's 20 Hz / median(5) / mean(11) / gradient, 8 samples late.

    Eight future grid samples (0.4 s) avoid right-edge padding in both filtered
    acceleration and its central derivative. Finite segments shorter than 11
    samples and interpolation gaps over 0.5 s remain NaN, just like evaluation.
    """
    if len(samples) < 3 or origin is None:
        return None, None
    t, values = np.array(samples, dtype=float).T
    dt = 0.05
    start = max(0, int(math.ceil((t[0] - origin) / dt - 1e-7)))
    end = int(math.floor((t[-1] - origin) / dt + 0.1))
    grid = origin + np.arange(start, end + 1) * dt
    if len(grid) < 19:
        return None, None
    sampled = np.full(len(grid), np.nan)
    mask = np.isfinite(t) & np.isfinite(values)
    t, values = t[mask], values[mask]
    for part in np.split(np.arange(len(t)), np.where(np.diff(t) > 0.5)[0] + 1):
        if len(part) >= 2:
            inside = (grid >= t[part[0]]) & (grid <= t[part[-1]])
            sampled[inside] = np.interp(grid[inside], t[part], values[part])
    filtered = np.full(len(grid), np.nan)
    indices = np.flatnonzero(np.isfinite(sampled))
    for part in np.split(indices, np.where(np.diff(indices) != 1)[0] + 1):
        if len(part) < 11:
            continue
        x = sampled[part]
        x = np.median(np.lib.stride_tricks.sliding_window_view(
            np.pad(x, 2, mode='edge'), 5), axis=1)
        filtered[part] = np.convolve(np.pad(x, 5, mode='edge'),
                                     np.ones(11) / 11, mode='valid')
    derivative = np.full(len(grid), np.nan)
    indices = np.flatnonzero(np.isfinite(filtered))
    for part in np.split(indices, np.where(np.diff(indices) != 1)[0] + 1):
        if len(part) >= 3:
            derivative[part] = np.gradient(filtered[part], dt)
    return tuple(float(a[-9]) if np.isfinite(a[-9]) else None
                 for a in (filtered, derivative))


def load_assets(config, root):
    """Read geometry only; archived outcomes are never live HUD state."""
    ref = config['reference']
    errors = []

    def read(key):
        if not ref.get(key):
            return {}
        path = Path(ref[key]).expanduser()
        path = path if path.is_absolute() else Path(root) / path
        try:
            return yaml.safe_load(path.read_text()) or {}
        except (OSError, yaml.YAMLError) as exc:
            errors.append(f'{key}: {exc}')
            return {}

    candidate = read('candidate_file').get('candidate', {})
    parking = copy.deepcopy(candidate.get('parking', {}))
    scene = read('parking_scene_file').get('parking_scene', {})
    if ref.get('parking_scene_file'):
        # A missing override must not silently use a different parking target.
        parking = dict(parking, goal_pose=scene['target']['pose'],
                       slot_boundary=scene['target']['slot_boundary']) if scene else {}
    return {
        'candidate': candidate, 'parking': parking,
        'scenarios': read('scenarios_file').get('scenarios', {}),
        'signals': read('signal_mapping_file').get('signals', []),
        'parking_path': read('parking_path_file').get('path', []), 'errors': errors,
    }


class HudData:
    """Short callbacks write observations; consumers receive independent snapshots."""

    def __init__(self, config, assets, clock=time.monotonic):
        self.config, self.assets, self.clock = config, assets, clock
        self.lock = threading.RLock()
        self.values = {}
        self.samples = deque(maxlen=400)
        self.origin = self.last_stamp = None
        self.event = {}
        self.metadata = {}
        self.session = None
        self.parking = None
        self.carla_epoch = None

    def put(self, key, value):
        with self.lock:
            self.values[key] = (self.clock(), value)

    def log_event(self, event):
        with self.lock:
            token = event.get('token')
            if not token or event.get('command') not in ('begin', 'record', 'finish'):
                return
            new = token != self.session
            if new:
                self.session, self.metadata = token, {}
                self.values.pop('nmpc_context', None)
                # ROAD_DRIVING can arrive before begin from the parking owner.
                if self.parking != 'ROAD_DRIVING':
                    self.parking = None
                self.samples.clear()
                self.origin = self.last_stamp = None
            if event['command'] == 'begin':
                self.metadata = copy.deepcopy(event)
            if event['command'] == 'record' and self.event.get('command') != 'record':
                self.samples.clear()
                self.origin = self.last_stamp = None
            self.event = copy.deepcopy(event)

    def parking_event(self, state):
        with self.lock:
            if state == 'WAIT_STOP':
                self.values.pop('nmpc_context', None)
            self.parking = state if state in (
                'ROAD_DRIVING', 'WAIT_STOP', 'PARKING', 'PARKED', 'PARKING_FAILED') else None

    def carla(self, value):
        with self.lock:
            epoch = value.get('epoch')
            if epoch != self.carla_epoch:
                if self.carla_epoch is not None:
                    self.values.clear()
                    self.samples.clear()
                    self.event, self.metadata, self.parking = {}, {}, None
                    self.origin = self.last_stamp = self.session = None
                self.carla_epoch = epoch
            self.put('carla', value)

    def _fresh(self, key, now):
        entry = self.values.get(key)
        if entry and now - entry[0] <= self.config['hud']['stale_s']:
            return entry[1]
        return None

    def odometry(self, pose, speed, stamp):
        with self.lock:
            if self.last_stamp is not None and stamp < self.last_stamp:
                self.values.clear()
                self.samples.clear()
                self.origin = None
                self.event, self.metadata, self.parking = {}, {}, None
                self.session = None
            if self.last_stamp is not None and stamp == self.last_stamp:
                return
            self.last_stamp = stamp
            now = self.clock()
            trajectory = self._fresh('trajectory', now)
            measured = tracking(pose, trajectory)
            self.put('tracking', measured)
            self.put('odom', {'pose': pose, 'speed': speed})
            if trajectory:
                if self.origin is None:
                    self.origin = stamp
                accel = self._fresh('acceleration', now)
                self.samples.append((stamp, accel if accel is not None else math.nan))

    def snapshot(self):
        with self.lock:
            now = self.clock()
            values = {k: copy.deepcopy(self._fresh(k, now)) for k in self.values}
            last_context = copy.deepcopy(self.values.get('nmpc_context', (0, None))[1])
            if values.get('engage_alive') is True:
                values['engage'] = self.values.get('engage', (0, None))[1]
            elif values.get('engage_alive') is False:
                values['engage'] = None
            event, meta, parking = copy.deepcopy(
                self.event), copy.deepcopy(
                self.metadata), self.parking
            samples, origin = list(self.samples), self.origin
        if values.get('parking_alive') is False and parking not in ('PARKED', 'PARKING_FAILED'):
            parking = None
        odom, carla = values.get('odom') or {}, values.get('carla') or {}
        pose = odom.get('pose')
        scenario = meta.get('scenario')
        definition = meta.get('scenario_definition') or self.assets['scenarios'].get(scenario, {})
        candidate_active = scenario in self.config['reference']['candidate_scenarios']
        route = (self.assets['candidate'].get('reference_path', []) if candidate_active
                 else definition.get('reference_path', []))
        route_name = self.assets['candidate'].get(
            'id', '--') if candidate_active else scenario or '--'
        measured = values.get('tracking') or {}
        trajectory = values.get('trajectory') or []
        if not values.get('trajectory') or not odom:
            measured = {}
        projection = progress(pose, route)
        # Leaving the road for parking cannot be advertised as meaningful road progress.
        if projection and projection['error'] > 5:
            projection = None
        goal = self.assets['parking'].get('goal_pose') if candidate_active else None
        approach = self.assets['parking'].get('approach_pose') if candidate_active else None
        parking_pose = carla.get('pose')  # same vehicle origin as run_parking.py
        distance = yaw_error = approach_distance = None
        if goal and parking_pose:
            distance = math.hypot(parking_pose[0] - goal['x'], parking_pose[1] - goal['y'])
            yaw_error = abs(wrap(parking_pose[2] - goal['yaw']))
        if pose and approach:
            approach_distance = math.hypot(pose[0] - approach['x'], pose[1] - approach['y'])
        # Published terminal state is retained after owner exit, but never across relocation.
        if parking == 'PARKED' and (distance is None or distance > 1):
            parking = None
        signals = values.get('signals') or {}
        signal_status = values.get('signal_status') or {}
        selected_signal = None
        if projection and candidate_active and signal_status.get(
                'ready') and carla.get('front_s') is not None:
            for entry in self.assets['signals']:
                remaining = project(entry['carla_stop_pose'], route)['s_m'] - carla['front_s']
                color = signals.get(entry['publish_id'])
                if -3 <= remaining <= self.config['hud']['signal_range_m'] and color:
                    item = {'id': entry['opendrive_id'], 'color': color, 'distance': remaining}
                    if selected_signal is None or remaining < selected_signal['distance']:
                        selected_signal = item
        lead = carla.get('lead_gap') if candidate_active else None
        object_ok = (values.get('object_status') or {}).get('ready', False)
        objects = values.get('objects') if object_ok else None
        object_ok = object_ok and objects is not None
        if not object_ok:
            lead = None
        lead_near = lead is not None and 0 <= lead <= self.config['hud']['npc_range_m']
        approach_near = (approach_distance is not None
                         and approach_distance <= self.config['hud']['parking_approach_m'])
        phase, state, inferred = resolve_phase(
            parking, event, values.get('engage') if odom else None,
            bool(selected_signal), lead_near, approach_near)
        if not odom and not carla and phase not in ('FAILED', 'READY'):
            phase, state, inferred = '--', '--', False
        if phase in ('READY', 'PARKING', 'PARKED'):
            # A prior route during manager reset is not this run's reference;
            # the last ROAD trajectory is not the parking follower's reference.
            measured = {}
        acceleration, jerk = evaluated_motion(
            samples, origin) if odom and trajectory else (
            None, None)
        if phase == 'READY':
            acceleration = jerk = None
        controller = meta.get('controller')
        controller = {'stock': 'Stock MPC + PID', 'autoware_stock': 'Stock MPC + PID',
                      'nmpc_active': 'NMPC ACTIVE',
                      'nmpc_shadow': 'Stock + NMPC SHADOW'}.get(
            controller, controller or '--')
        if phase in ('PARKING', 'PARKED') and meta.get('controller') != 'nmpc_active':
            controller = 'Parking follower'
        adaptive = values.get('nmpc_context')
        # Retain completed-run controller identity, while live numbers still expire.
        identity = adaptive or (last_context if phase == 'PARKED' else None)
        if identity:
            controller = ('Context-Adaptive NMPC' if identity.get('weight_mode') == 'adaptive'
                          else 'Common NMPC')
            if identity.get('adaptive_shadow'):
                controller = 'Common NMPC + Shadow'
        if adaptive:
            if adaptive.get('reference_v') is not None:
                measured['target'] = adaptive['reference_v']
            if adaptive.get('e_y') is not None:
                measured['cte'] = adaptive['e_y']
        return dict(phase=phase, state=state, inferred=inferred, controller=controller,
                    route_name=route_name, route=route, progress=projection, pose=pose,
                    speed=odom.get('speed'), steering=values.get('steering'),
                    gear=carla.get('gear'),
                    trajectory=[] if phase in ('READY', 'PARKING', 'PARKED') else trajectory,
                    **measured, acceleration=acceleration, jerk=jerk,
                    signal=selected_signal, lead_gap=lead, objects=objects,
                    min_gap=carla.get('min_gap') if object_ok else None,
                    parking_distance=distance, parking_yaw=yaw_error, parking_goal=goal,
                    parking_approach=approach,
                    parking_boundary=self.assets['parking'].get(
                        'slot_boundary', []) if candidate_active else [],
                    parking_path=self.assets['parking_path'] if candidate_active else [],
                    collisions=carla.get('collisions'), npc_poses=carla.get('npc_poses', []),
                    stale=not bool(odom), adaptive=adaptive, session=self.session)
