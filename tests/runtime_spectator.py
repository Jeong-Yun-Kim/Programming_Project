"""Record CARLA frame/camera timing while a separately launched runner drives.

Reads snapshots and actor state only; never ticks, moves, or spawns actors.
Start before the runner: python3 tests/runtime_spectator.py frames.csv --seconds 150
"""
import argparse
import csv
import math
from pathlib import Path
import time

import carla


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('output', type=Path)
    parser.add_argument('--seconds', type=float, default=90.0)
    parser.add_argument('--host', default='localhost')
    parser.add_argument('--port', type=int, default=2000)
    args = parser.parse_args()
    if not math.isfinite(args.seconds) or args.seconds <= 0:
        parser.error('--seconds must be finite and positive')
    client = carla.Client(args.host, args.port)
    client.set_timeout(2.0)
    world = client.get_world()
    spectator = world.get_spectator()
    args.output.parent.mkdir(parents=True, exist_ok=True)
    with args.output.open('x') as stream:
        writer = csv.writer(stream)
        writer.writerow(['wall', 'frame', 'sim', 'x', 'y', 'speed', 'accel',
                         'throttle', 'brake', 'steer', 'camera_x', 'camera_y', 'camera_yaw'])
        deadline = time.monotonic() + args.seconds
        ego = frame = None
        while time.monotonic() < deadline:
            if ego is None:
                ego = next((a for a in world.get_actors().filter('vehicle.*')
                            if a.attributes.get('role_name') == 'ego_vehicle'), None)
                if ego is None:
                    time.sleep(0.2)
                    continue
            snapshot = world.get_snapshot()
            if snapshot.frame == frame:
                time.sleep(0.002)
                continue
            frame = snapshot.frame
            actor = snapshot.find(ego.id)
            if actor is None:
                ego = None
                continue
            transform = actor.get_transform()
            velocity = actor.get_velocity()
            acceleration = actor.get_acceleration()
            forward = transform.get_forward_vector()
            try:
                camera = spectator.get_transform()
                control = ego.get_control()
            except RuntimeError:
                ego = None
                continue
            writer.writerow([
                time.monotonic(), frame, snapshot.timestamp.elapsed_seconds,
                transform.location.x, transform.location.y, velocity.length(),
                acceleration.x*forward.x + acceleration.y*forward.y + acceleration.z*forward.z,
                control.throttle, control.brake, control.steer,
                camera.location.x, camera.location.y, camera.rotation.yaw])
    print(args.output)


if __name__ == '__main__':
    main()
