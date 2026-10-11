"""Explicit reverse-entry configuration using the existing Hybrid A* search."""
import copy
import math
import time

from .hybrid_astar_parking import path_metadata, wrap


def apply_maneuver(parking, maneuver):
    """Separate body goal from fixed slot geometry; never silently move a slot."""
    original, goal = parking['goal_pose'], maneuver['goal_pose']
    if math.hypot(goal['x']-original['x'], goal['y']-original['y']) > 1e-6:
        raise ValueError('Reverse maneuver must preserve the surveyed target center')
    inward = maneuver['slot_inward_yaw']
    if abs(wrap(inward-original['yaw'])) > 1e-6:
        raise ValueError('Reverse maneuver must preserve the surveyed slot inward axis')
    if abs(abs(wrap(goal['yaw']-inward))-math.pi) > 1e-6:
        raise ValueError('Reverse-entry goal must explicitly face the open slot mouth')
    result = copy.deepcopy(parking)
    result['goal_pose'] = dict(original, **goal)
    result['slot_inward_yaw'] = inward
    return result


def plan_maneuver(planner, start, parking, maneuver=None, timeout=90.):
    goal = [parking['goal_pose'][k] for k in ('x', 'y', 'yaw')]
    if maneuver is None:
        return planner.plan(start, goal, timeout=timeout)
    # The surveyed entrance is a same-direction via pose, not an extra stop.
    # A physical aisle setup is necessary to back into the one-ended slot.
    targets = [(parking['entrance_pose'], 1), (maneuver['staging_pose'], 1),
               (parking['goal_pose'], -1)]
    path, stages = [list(start[:3])+[1]], []
    began = time.monotonic()
    for target, direction in targets:
        remaining = timeout-(time.monotonic()-began)
        if remaining <= 0:
            raise RuntimeError('Reverse-entry planning time budget exhausted')
        chunk = planner.plan(path[-1], [target[k] for k in ('x', 'y', 'yaw')],
            timeout=remaining, directions=(direction,), goal_direction=direction)
        path.extend(chunk[1:])
        stages.append(dict(planner.stats))
    meta = path_metadata(path)
    if meta['directions'] != [1, -1] or any(s['length_m'] <= 1. for s in meta['segments']):
        raise RuntimeError('Reverse entry requires physical forward approach and reverse entry')
    if not planner.path_valid(path) or not planner.map.in_slot(path[-1]):
        raise RuntimeError('Reverse-entry swept path or final slot footprint is invalid')
    planner.stats = dict(stages=stages, elapsed_s=time.monotonic()-began,
                         states=len(path), collision_checks=planner.map.checks)
    return path
