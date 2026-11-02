#!/usr/bin/env python3
"""Replay accepted parking geometry into a new immutable reference artifact."""

import argparse
from dataclasses import asdict, replace
from datetime import datetime, timezone
import hashlib
import json
from pathlib import Path
import subprocess
import sys

import yaml

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / 'ros2_ws/src/project_support'))
from project_support.hybrid_astar_parking import (  # noqa: E402,I100
    CollisionMap, HybridAStar, Vehicle)
from project_support.reference_adapters import (  # noqa: E402
    parking_reference, ParkingSpeedProfile)
from project_support.reference_trajectory import FinalGoal  # noqa: E402

ACCEPTED = ROOT / 'configs/generated/validation/reverse_parking_live_20261011/stage_e/parking'


def payload(reference):
    return {key: value for key, value in asdict(reference).items() if not key.startswith('_')}


def validate(path_file, maneuver_file, dt, output_root):
    path_file, maneuver_file = Path(path_file).resolve(), Path(maneuver_file).resolve()
    source_result = path_file.with_name('result.yaml')
    map_file = path_file.with_name('collision_map.yaml')
    raw = yaml.safe_load(path_file.read_text())
    result = yaml.safe_load(source_result.read_text())
    saved = yaml.safe_load(map_file.read_text())
    maneuver = yaml.safe_load(maneuver_file.read_text())
    if raw['coordinates'] != 'ROS map':
        raise ValueError('Source path must be ROS map body poses')
    if result['PARKING_DRIVE'] != 'SUCCESS' or result['COLLISIONS']:
        raise ValueError('Source must be accepted zero-collision parking evidence')
    sha = hashlib.sha256(path_file.read_bytes()).hexdigest()
    goal = FinalGoal(maneuver_file.stem, **maneuver['goal_pose'])
    profile = ParkingSpeedProfile.from_config(maneuver)
    exact = parking_reference(raw['path'], trajectory_id=f'accepted-parking:{sha}',
                              final_goal=goal, profile=profile, dt=None)
    sampled = exact.resample(dt)
    # Reuse the existing swept collision check with the saved planning margin.
    vehicle = replace(Vehicle(**saved['vehicle']), margin=saved['planning_margin_m'])
    grid = CollisionMap(saved['boxes'][:-3], saved['bounds'], vehicle,
                        [goal.x, goal.y, goal.yaw], slot_yaw=saved['slot_inward_yaw'])
    planner = HybridAStar(grid, swept=True)
    sampled_path = [[p.x, p.y, p.yaw, p.direction] for p in sampled.points]
    source_free = planner.path_valid(raw['path'])
    sampled_free = planner.path_valid(sampled_path)
    if not source_free or not sampled_free or not grid.in_slot(sampled_path[-1]):
        raise ValueError('Original/resampled swept path or final footprint is invalid')
    directions = [s[0].direction for s in sampled.segments]
    cusps = []
    for sid, (before, after) in enumerate(zip(sampled.segments, sampled.segments[1:])):
        if not (before[-1].is_stop and before[-1].is_cusp
                and after[0].is_stop and after[0].is_cusp):
            raise ValueError('Cusp stop metadata lost')
        cusps.append({'from_segment': sid, 'to_segment': sid + 1,
                      'from_direction': before[-1].direction, 'to_direction': after[0].direction,
                      'pose': [after[0].x, after[0].y, after[0].yaw],
                      'incoming_last_time': before[-1].t, 'outgoing_start_time': after[0].t})
    if directions != raw['directions'] or len(cusps) != len(raw['cusps']):
        raise ValueError('Source directions/cusps changed')
    sources = [path_file, source_result, map_file, maneuver_file, Path(__file__).resolve(),
               ROOT / 'ros2_ws/src/project_support/project_support/reference_trajectory.py',
               ROOT / 'ros2_ws/src/project_support/project_support/reference_adapters.py',
               ROOT / 'ros2_ws/src/project_support/project_support/parking_speed.py']
    summary = {
        'validation': 'OFFLINE_REFERENCE_REPLAY_PASSED', 'live_drive_performed': False,
        'source': str(path_file.relative_to(ROOT)), 'trajectory_id': sampled.trajectory_id,
        'frame_id': sampled.frame_id, 'reference_point': sampled.reference_point,
        'yaw': 'physical body heading',
        'curvature_convention': 'd(body_yaw)/d(signed_path_distance)',
        'number_of_points': len(sampled.points), 'duration': sampled.duration,
        'exact_number_of_points': len(exact.points), 'exact_duration': exact.duration,
        'exact_planned_path_length_m': exact.length, 'resampled_path_length_m': sampled.length,
        'directions': directions,
        'segments': [{'segment_id': s[0].segment_id, 'direction': s[0].direction,
                      'number_of_points': len(s), 'start_time': s[0].t, 'end_time': s[-1].t}
                     for s in sampled.segments],
        'cusps': cusps, 'final_goal': asdict(goal),
        'final_goal_sample_count': sum(p.is_final_goal for p in sampled.points),
        'v_min': min(p.v_ref for p in sampled.points),
        'v_max': max(p.v_ref for p in sampled.points),
        'curvature_min': min(p.curvature for p in sampled.points),
        'curvature_max': max(p.curvature for p in sampled.points), 'resampling_dt': dt,
        'profile': asdict(profile), 'source_swept_collision_free': source_free,
        'reference_swept_collision_free': sampled_free, 'planning_margin_m': vehicle.margin,
        'source_collision_count': len(result['COLLISIONS']),
        'source_drive_verdict': result['PARKING_DRIVE'],
        'git_head': subprocess.check_output(
            ['git', '-C', str(ROOT), 'rev-parse', 'HEAD'], text=True).strip(),
        'source_sha256': {str(p.relative_to(ROOT)): hashlib.sha256(p.read_bytes()).hexdigest()
                          for p in sources}}
    out = Path(output_root) / datetime.now(timezone.utc).strftime('%Y%m%dT%H%M%S_%fZ')
    out.mkdir(parents=True, exist_ok=False)
    for name, data in [('summary.json', summary), ('reference_exact.json', payload(exact)),
                       ('reference_dt.json', payload(sampled))]:
        with (out / name).open('x') as stream:
            json.dump(data, stream, indent=2, allow_nan=False)
            stream.write('\n')
    return out, summary


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--path', type=Path, default=ACCEPTED / 'path.yaml')
    parser.add_argument('--maneuver', type=Path,
                        default=ROOT / 'configs/parking/reverse_candidate_0136.yaml')
    parser.add_argument('--dt', type=float, default=.1)
    parser.add_argument('--output-root', type=Path, default=ROOT / 'results/reference_trajectory')
    args = parser.parse_args()
    out, summary = validate(args.path, args.maneuver, args.dt, args.output_root)
    print(json.dumps({'evidence': str(out), 'directions': summary['directions'],
                      'cusps': len(summary['cusps']), 'duration': summary['duration']}, indent=2))


if __name__ == '__main__':
    main()
