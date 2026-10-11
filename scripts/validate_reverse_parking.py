#!/usr/bin/env python3
"""Offline Stage A against the preserved measured CARLA collision-map fixture."""
import argparse
from dataclasses import replace
from datetime import datetime, timezone
import hashlib
from pathlib import Path
import sys

import yaml

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT/'ros2_ws/src/project_support'))
from project_support.hybrid_astar_parking import (
    CollisionMap, HybridAStar, Vehicle, path_metadata, swept_path_clearance)
from project_support.parking_maneuver import apply_maneuver, plan_maneuver
from project_support.parking_scene import apply_layout


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--maneuver-config', type=Path, required=True)
    parser.add_argument('--start', choices=('approach_actual', 'handoff_actual'), default='approach_actual')
    parser.add_argument('--output-dir', type=Path, default=ROOT/'results/parking/reverse_validation')
    args = parser.parse_args()
    fixture = ROOT/'configs/generated/validation/candidate_0136_verified'
    maneuver = yaml.safe_load(args.maneuver_config.read_text())
    sources = [args.maneuver_config, ROOT/maneuver['collision_map_file'], fixture/'validation.yaml']
    scene_file = ROOT/maneuver['scene_config']
    sources.append(scene_file)
    scene = yaml.safe_load(scene_file.read_text())['parking_scene']
    parking = apply_maneuver(apply_layout(yaml.safe_load(sources[2].read_text())['candidate']['parking'], scene), maneuver)
    saved = yaml.safe_load(sources[1].read_text())
    sources += [Path(__file__), *[ROOT/'ros2_ws/src/project_support/project_support'/f'{name}.py'
        for name in ('hybrid_astar_parking', 'parking_maneuver', 'parking_scene')]]
    vehicle = Vehicle(**saved['vehicle' if args.start == 'approach_actual' else 'handoff_vehicle'])
    goal = [parking['goal_pose'][k] for k in ('x', 'y', 'yaw')]
    grid = CollisionMap(saved['boxes'][:-3], saved['bounds'],
        replace(vehicle, margin=saved['planning_margin_m']), goal,
        slot_yaw=parking['slot_inward_yaw'])
    folder = args.output_dir/datetime.now(timezone.utc).strftime('%Y%m%dT%H%M%S_%fZ')
    folder.mkdir(parents=True, exist_ok=False)
    report = dict(mode='offline', PARKING_PATH='FAILED', PARKING_DRIVE='NOT_RUN', FULL_MISSION='NOT_RUN',
        goal_heading_status=maneuver['goal_heading_status'], actual_start_pose=saved[args.start],
        target_pose=parking['goal_pose'], slot_inward_yaw=parking['slot_inward_yaw'],
        source_sha256={str(p): hashlib.sha256(p.read_bytes()).hexdigest() for p in sources})
    try:
        planner = HybridAStar(grid, swept=True)
        path = plan_maneuver(planner, saved[args.start], parking, maneuver)
        metadata = path_metadata(path)
        (folder/'path.yaml').write_text(yaml.safe_dump(dict(path=path, **metadata), sort_keys=False))
        obstacles = dict(saved.get('static_vehicle_boxes', {}), **saved['parked_actor_boxes'])
        sweep = swept_path_clearance(path, vehicle, obstacles, grid)
        report.update(PARKING_PATH='SUCCESS', planner=planner.stats,
            segments=metadata['segments'], directions=metadata['directions'], cusps=metadata['cusps'],
            swept_path=sweep, minimum_clearance_m=min(sweep['conservative_clearance_m'].values()),
            final_slot_valid=grid.in_slot(path[-1]))
    except Exception as error:
        report['error'] = f'{type(error).__name__}: {error}'
    (folder/'result.yaml').write_text(yaml.safe_dump(report, sort_keys=False))
    print(yaml.safe_dump(report, sort_keys=False))
    print('RESULT', folder/'result.yaml')
    return 0 if report['PARKING_PATH'] == 'SUCCESS' else 2


if __name__ == '__main__':
    raise SystemExit(main())
