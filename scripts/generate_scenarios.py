#!/usr/bin/env python3
"""Freeze a deterministic driving-lane route from the installed Town05 OpenDRIVE."""

import argparse
import hashlib
import math
from pathlib import Path

import carla
import yaml

ROOT = Path(__file__).resolve().parents[1]


def pose(waypoint):
    transform = waypoint.transform
    return dict(x=round(transform.location.x, 6), y=round(-transform.location.y, 6),
                z=round(transform.location.z, 6),
                yaw=math.atan2(math.sin(-math.radians(transform.rotation.yaw)),
                               math.cos(-math.radians(transform.rotation.yaw))))


def generate(xodr):
    content = xodr.read_text()
    road_map = carla.Map('Town05', content)
    start = road_map.get_waypoint(carla.Location(x=-164.732, y=-95.142, z=0.3),
                                  lane_type=carla.LaneType.Driving)
    path, distance, heading = [start], 0.0, 0.0
    # At junctions stay on the smoothest forward continuation. This avoids
    # artificial U-turns and preserves the proven straight_30m initial segment.
    while True:
        previous = path[-1]
        candidates = [w for w in previous.next(2.0) if w.lane_type == carla.LaneType.Driving]
        if not candidates:
            raise RuntimeError('Driving lane ended before curve was found')
        def turn(w):
            return abs((w.transform.rotation.yaw - previous.transform.rotation.yaw + 180) % 360 - 180)
        following = min(candidates, key=lambda w: (turn(w), w.road_id, w.lane_id, w.s))
        step = previous.transform.location.distance(following.transform.location)
        if distance + step > 120:
            break
        distance += step
        heading += turn(following)
        path.append(following)
    if distance < 70 or heading < 45 or path[-1].is_junction:
        raise RuntimeError(f'No suitable curve: distance={distance}, heading={heading}')
    start_pose = dict(x=-164.732, y=95.142, z=0.3, yaw=math.radians(179.914))
    common = dict(map='Town05', vehicle='vehicle.lincoln.mkz_2020', start_pose=start_pose,
                  timeout_s=120.0, goal_position_tolerance_m=1.5,
                  goal_yaw_tolerance_rad=0.2, stopped_speed_mps=0.15)
    return dict(schema_version=1, coordinate_system='ROS map: meters, yaw radians; CARLA y/yaw negated',
                source=dict(file=xodr.name, sha256=hashlib.sha256(content.encode()).hexdigest(),
                            method='carla.Map(OpenDRIVE).get_waypoint + next(2m), minimum heading change',
                            topology_edge_count=len(road_map.get_topology())), scenarios={
        'straight_30m': dict(common, description='Original verified stock baseline; exact goal preserved.',
                            goal_pose=dict(x=-194.731781, y=95.187126, z=0.0, yaw=3.1400863694),
                            waypoints=[], route_length_m=30.0),
        'curve_01': dict(common, description='Same spawn and straight segment, then the west Town05 bend on road 9 lane -2.',
                         goal_pose=pose(path[-1]), waypoints=[pose(path[20]), pose(path[40])],
                         route_length_m=round(distance, 6), cumulative_heading_change_deg=round(heading, 6),
                         lane_sequence=[list(k) for k in dict.fromkeys((w.road_id, w.lane_id) for w in path)],
                         reference_path=[dict(pose(w), road_id=w.road_id, lane_id=w.lane_id,
                                              s=round(w.s, 6)) for w in path])})


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--xodr', type=Path, default=Path.home() / 'carla/CarlaUE4/Content/Carla/Maps/OpenDrive/Town05.xodr')
    parser.add_argument('--output', type=Path, default=ROOT / 'configs/scenarios.yaml')
    args = parser.parse_args()
    result = generate(args.xodr)
    args.output.parent.mkdir(parents=True, exist_ok=True)
    args.output.write_text(yaml.safe_dump(result, sort_keys=False, allow_unicode=True))
    print(f'Saved {args.output}: curve length={result["scenarios"]["curve_01"]["route_length_m"]} m, '
          f'heading={result["scenarios"]["curve_01"]["cumulative_heading_change_deg"]} deg')


if __name__ == '__main__':
    main()
