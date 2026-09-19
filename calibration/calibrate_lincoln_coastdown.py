#!/usr/bin/env python3

import csv
from datetime import datetime
from pathlib import Path

import carla
import numpy as np


HOST = "127.0.0.1"
PORT = 2000

DT = 0.05

PRECHARGE_THROTTLE = 0.8
PRECHARGE_SPEED = 5.8

TEST_THROTTLES = [
    0.0,
    0.1,
    0.2,
    0.3,
    0.4,
]

MAX_TEST_TIME = 10.0
MIN_SPEED = 0.15

SPAWN = carla.Transform(
    carla.Location(
        x=-164.732,
        y=-95.142,
        z=0.50,
    ),
    carla.Rotation(
        yaw=-179.914,
    ),
)

OUT_DIR = (
    Path.home()
    / "Programming_Project"
    / "calibration"
)


def longitudinal_velocity(vehicle):
    tf = vehicle.get_transform()
    f = tf.get_forward_vector()
    v = vehicle.get_velocity()

    return (
        v.x * f.x
        + v.y * f.y
        + v.z * f.z
    )


def reset_vehicle(world, vehicle):
    vehicle.apply_control(
        carla.VehicleControl(
            throttle=0.0,
            brake=1.0,
            steer=0.0,
            hand_brake=True,
            manual_gear_shift=True,
            gear=1,
        )
    )

    vehicle.set_transform(SPAWN)

    vehicle.set_target_velocity(
        carla.Vector3D(0, 0, 0)
    )

    vehicle.set_target_angular_velocity(
        carla.Vector3D(0, 0, 0)
    )

    for _ in range(10):
        world.tick()

    vehicle.apply_control(
        carla.VehicleControl(
            throttle=0.0,
            brake=0.0,
            steer=0.0,
            hand_brake=False,
            manual_gear_shift=True,
            gear=1,
        )
    )


def update_camera(world, vehicle):
    tf = vehicle.get_transform()
    f = tf.get_forward_vector()

    loc = carla.Location(
        x=tf.location.x - 8 * f.x,
        y=tf.location.y - 8 * f.y,
        z=tf.location.z + 3.5,
    )

    world.get_spectator().set_transform(
        carla.Transform(
            loc,
            carla.Rotation(
                pitch=-15,
                yaw=tf.rotation.yaw,
            ),
        )
    )


def local_dvdt(times, velocities):
    n = len(times)
    result = np.full(n, np.nan)

    half_window = 4

    for i in range(n):
        a = max(0, i - half_window)
        b = min(n, i + half_window + 1)

        if b - a < 3:
            continue

        t = times[a:b]
        v = velocities[a:b]

        result[i] = np.polyfit(
            t,
            v,
            1,
        )[0]

    return result


def main():
    OUT_DIR.mkdir(
        parents=True,
        exist_ok=True,
    )

    client = carla.Client(
        HOST,
        PORT,
    )
    client.set_timeout(10)

    world = client.get_world()

    if (
        world.get_map()
        .name
        .split("/")[-1]
        != "Town05"
    ):
        world = client.load_world(
            "Town05"
        )

    original = world.get_settings()

    settings = world.get_settings()
    settings.synchronous_mode = True
    settings.fixed_delta_seconds = DT

    world.apply_settings(settings)

    vehicle = None
    records = []

    try:
        bp = (
            world
            .get_blueprint_library()
            .find("vehicle.lincoln.mkz_2020")
        )

        bp.set_attribute(
            "role_name",
            "calibration_vehicle",
        )

        vehicle = world.try_spawn_actor(
            bp,
            SPAWN,
        )

        if vehicle is None:
            raise RuntimeError(
                "vehicle spawn failed"
            )

        for test_throttle in TEST_THROTTLES:

            print()
            print("=" * 50)
            print(
                f"TEST THROTTLE "
                f"{test_throttle:.1f}"
            )
            print("=" * 50)

            reset_vehicle(
                world,
                vehicle,
            )

            # 자연스럽게 5.8 m/s까지 가속
            while True:
                vehicle.apply_control(
                    carla.VehicleControl(
                        throttle=PRECHARGE_THROTTLE,
                        brake=0.0,
                        steer=0.0,
                        hand_brake=False,
                        manual_gear_shift=True,
                        gear=1,
                    )
                )

                world.tick()
                update_camera(
                    world,
                    vehicle,
                )

                speed = longitudinal_velocity(
                    vehicle
                )

                if speed >= PRECHARGE_SPEED:
                    break

            print(
                f"precharge complete: "
                f"{speed:.3f} m/s"
            )

            start_time = (
                world.get_snapshot()
                .timestamp
                .elapsed_seconds
            )

            current_run = []

            while True:
                vehicle.apply_control(
                    carla.VehicleControl(
                        throttle=test_throttle,
                        brake=0.0,
                        steer=0.0,
                        hand_brake=False,
                        manual_gear_shift=True,
                        gear=1,
                    )
                )

                world.tick()

                snapshot = world.get_snapshot()

                now = (
                    snapshot
                    .timestamp
                    .elapsed_seconds
                )

                elapsed = now - start_time

                speed = longitudinal_velocity(
                    vehicle
                )

                current_run.append({
                    "throttle":
                        test_throttle,
                    "elapsed_s":
                        elapsed,
                    "speed_mps":
                        speed,
                })

                update_camera(
                    world,
                    vehicle,
                )

                if (
                    elapsed >= MAX_TEST_TIME
                    or speed <= MIN_SPEED
                ):
                    break

            t = np.array([
                r["elapsed_s"]
                for r in current_run
            ])

            v = np.array([
                r["speed_mps"]
                for r in current_run
            ])

            a = local_dvdt(t, v)

            for row, accel in zip(
                current_run,
                a,
            ):
                row["dvdt_mps2"] = accel
                records.append(row)

            print(
                f"end speed: "
                f"{v[-1]:.3f} m/s"
            )

        timestamp = datetime.now().strftime(
            "%Y%m%d_%H%M%S"
        )

        raw_path = (
            OUT_DIR
            / f"coastdown_{timestamp}.csv"
        )

        with raw_path.open(
            "w",
            newline="",
        ) as f:
            writer = csv.DictWriter(
                f,
                fieldnames=[
                    "throttle",
                    "elapsed_s",
                    "speed_mps",
                    "dvdt_mps2",
                ],
            )

            writer.writeheader()
            writer.writerows(records)

        latest = (
            OUT_DIR
            / "coastdown_latest.csv"
        )

        latest.write_bytes(
            raw_path.read_bytes()
        )

        print()
        print(
            "saved:",
            raw_path,
        )

    finally:
        if vehicle is not None:
            vehicle.destroy()

        world.apply_settings(
            original
        )


if __name__ == "__main__":
    main()
