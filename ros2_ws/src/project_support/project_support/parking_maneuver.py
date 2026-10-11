"""Explicit reverse-entry configuration using the existing Hybrid A* search."""
import copy
import math
import time

from .hybrid_astar_parking import path_metadata, rectangle_corners, vehicle_box, wrap


def reverse_region_free(pose, vehicle, maneuver):
    """Keep the complete inflated body west of the measured entrance curb."""
    corners = rectangle_corners(vehicle_box(pose, vehicle, vehicle.margin))
    return bool(corners[:, 0].max() < maneuver['lot_interior_max_x'])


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
    # The measured curb is traversable in the validated forward approach.
    # Turn around inside the lot; never send a reverse segment across that curb.
    # R*|delta yaw| reflects the arc length needed to change physical heading.
    # Default/legacy planners retain their original heading weight.
    if maneuver.get('strategy') != 'inside_lot_turn':
        raise ValueError('Reverse maneuver requires the validated forward-entry strategy')
    planner.heading_weight = planner.vehicle.wheelbase/math.tan(planner.vehicle.max_steer)
    targets = [(parking['entrance_pose'], (1,), 1),
               (maneuver['forward_entry_pose'], (1,), 1),
               (maneuver['turnaround_pose'], (1, -1), -1),
               (parking['goal_pose'], (-1,), -1)]
    path, stages = [list(start[:3])+[1]], []
    began = time.monotonic()
    for stage, (target, directions, direction) in enumerate(targets):
        remaining = timeout-(time.monotonic()-began)
        if remaining <= 0:
            raise RuntimeError('Reverse-entry planning time budget exhausted')
        original_bounds = planner.map.bounds
        try:
            if stage >= 2:
                lo_x, hi_x, lo_y, hi_y = original_bounds
                planner.map.bounds = (lo_x, min(hi_x, maneuver['lot_interior_max_x']), lo_y, hi_y)
            chunk = planner.plan(path[-1], [target[k] for k in ('x', 'y', 'yaw')],
                timeout=remaining, directions=directions, goal_direction=direction)
        finally:
            planner.map.bounds = original_bounds
        path.extend(chunk[1:])
        stages.append(dict(planner.stats))
    meta = path_metadata(path)
    if (len(meta['segments']) < 2 or meta['directions'][0] != 1 or meta['directions'][-1] != -1
            or any(s['length_m'] <= 1. for s in meta['segments'])):
        raise RuntimeError('Reverse entry requires physical forward approach and reverse entry')
    if not planner.path_valid(path) or not planner.map.in_slot(path[-1]):
        raise RuntimeError('Reverse-entry swept path or final slot footprint is invalid')
    planner.stats = dict(stages=stages, elapsed_s=time.monotonic()-began,
                         states=len(path), collision_checks=planner.map.checks,
                         heading_weight=planner.heading_weight,
                         lot_interior_max_x=maneuver['lot_interior_max_x'])
    return path
