#!/usr/bin/env python3

import csv
import math
import shutil
from datetime import datetime
from pathlib import Path

import carla
import numpy as np


HOST = "127.0.0.1"
PORT = 2000

FIXED_DT = 0.05

THROTTLES = [
    0.40,
    0.50,
    0.60,
    0.70,
    0.80,
    0.90,
    1.00,
]

MAX_RUN_TIME = 8.0
MAX_SPEED = 5.5

# 기존 baseline과 같은 Town05 위치
SPAWN = carla.Transform(
    carla.Location(
        x=-164.732,
        y=-95.142,
        z=0.50,
    ),
    carla.Rotation(
        pitch=0.0,
        yaw=-179.914,
        roll=0.0,
    ),
)

# 이번 프로젝트의 도로 주행 속도를 우선 커버
VELOCITY_BINS = np.array([
    0.0,
    0.5,
    1.0,
    1.5,
    2.0,
    2.5,
    3.0,
    3.5,
    4.0,
    4.5,
    5.0,
])

OUTPUT_DIR = (
    Path.home()
    / "Programming_Project"
    / "calibration"
)

SOURCE_MAP = (
    Path.home()
    / "autoware"
    / "install"
    / "autoware_carla_interface"
    / "share"
    / "autoware_carla_interface"
    / "accel_map.csv"
)


def tick_n(world, n):
    for _ in range(n):
        world.tick()


def longitudinal_velocity(vehicle):
    tf = vehicle.get_transform()
    forward = tf.get_forward_vector()
    vel = vehicle.get_velocity()

    return (
        vel.x * forward.x
        + vel.y * forward.y
        + vel.z * forward.z
    )


def longitudinal_acceleration(vehicle):
    tf = vehicle.get_transform()
    forward = tf.get_forward_vector()
    acc = vehicle.get_acceleration()

    return (
        acc.x * forward.x
        + acc.y * forward.y
        + acc.z * forward.z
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
        carla.Vector3D(0.0, 0.0, 0.0)
    )

    vehicle.set_target_angular_velocity(
        carla.Vector3D(0.0, 0.0, 0.0)
    )

    tick_n(world, 10)

    vehicle.apply_control(
        carla.VehicleControl(
            throttle=0.0,
            brake=1.0,
            steer=0.0,
            hand_brake=False,
            manual_gear_shift=True,
            gear=1,
        )
    )

    tick_n(world, 5)


def update_spectator(world, vehicle):
    tf = vehicle.get_transform()
    forward = tf.get_forward_vector()

    location = carla.Location(
        x=tf.location.x - forward.x * 8.0,
        y=tf.location.y - forward.y * 8.0,
        z=tf.location.z + 3.5,
    )

    rotation = carla.Rotation(
        pitch=-15.0,
        yaw=tf.rotation.yaw,
        roll=0.0,
    )

    world.get_spectator().set_transform(
        carla.Transform(location, rotation)
    )


def load_default_map():
    if not SOURCE_MAP.exists():
        print(
            f"[WARN] source accel map not found: "
            f"{SOURCE_MAP}"
        )
        return None, {}

    with SOURCE_MAP.open() as f:
        rows = list(csv.reader(f))

    velocities = np.array(
        [float(x) for x in rows[0][1:]],
        dtype=float,
    )

    data = {}

    for row in rows[1:]:
        throttle = float(row[0])

        data[round(throttle, 3)] = np.array(
            [float(x) for x in row[1:]],
            dtype=float,
        )

    return velocities, data


def default_acceleration(
    throttle,
    velocity,
    default_velocities,
    default_rows,
):
    if default_velocities is None:
        return 0.0

    key = round(throttle, 3)

    if key not in default_rows:
        return 0.0

    return float(
        np.interp(
            velocity,
            default_velocities,
            default_rows[key],
        )
    )


def build_candidate_map(
    records,
    output_path,
):
    default_velocities, default_rows = (
        load_default_map()
    )

    result = {}

    # throttle 0 행은 현재 Autoware 기본 map을 유지.
    zero_values = []

    for velocity in VELOCITY_BINS:
        zero_values.append(
            default_acceleration(
                0.0,
                velocity,
                default_velocities,
                default_rows,
            )
        )

    result[0.0] = zero_values

    for throttle in THROTTLES:
        run = [
            row
            for row in records
            if abs(
                row["throttle"] - throttle
            ) < 1e-6
        ]

        speeds = np.array([
            row["longitudinal_speed_mps"]
            for row in run
        ])

        accelerations = np.array([
            row["longitudinal_accel_mps2"]
            for row in run
        ])

        elapsed = np.array([
            row["run_elapsed_s"]
            for row in run
        ])

        # 첫 순간의 teleport/physics transient 제외
        valid = elapsed >= 0.15

        speeds = speeds[valid]
        accelerations = accelerations[valid]

        values = []

        max_measured_speed = (
            float(np.max(speeds))
            if len(speeds)
            else 0.0
        )

        for velocity in VELOCITY_BINS:
            # 해당 속도 주변 실제 측정치를 사용
            mask = np.abs(
                speeds - velocity
            ) <= 0.25

            if np.count_nonzero(mask) >= 3:
                value = float(
                    np.median(
                        accelerations[mask]
                    )
                )

            else:
                # 측정하지 못한 영역은 기존 map 유지.
                # 추측값으로 채우지 않는다.
                value = default_acceleration(
                    throttle,
                    velocity,
                    default_velocities,
                    default_rows,
                )

            values.append(value)

        result[throttle] = values

        print(
            f"throttle={throttle:.2f}: "
            f"max measured speed="
            f"{max_measured_speed:.3f} m/s"
        )

    # Autoware accel map은 같은 velocity에서
    # throttle이 증가할수록 acceleration도 증가해야 한다.
    throttle_rows = [
        0.0,
        *THROTTLES,
    ]

    for col in range(len(VELOCITY_BINS)):
        for i in range(1, len(throttle_rows)):
            prev_t = throttle_rows[i - 1]
            curr_t = throttle_rows[i]

            minimum = (
                result[prev_t][col]
                + 0.01
            )

            if result[curr_t][col] < minimum:
                result[curr_t][col] = minimum

    with output_path.open(
        "w",
        newline="",
    ) as f:
        writer = csv.writer(f)

        writer.writerow([
            "carla_lincoln_mkz_2020",
            *[
                f"{v:.2f}"
                for v in VELOCITY_BINS
            ],
        ])

        for throttle in throttle_rows:
            writer.writerow([
                f"{throttle:.3f}",
                *[
                    f"{value:.4f}"
                    for value
                    in result[throttle]
                ],
            ])


def write_summary(records, path):
    with path.open(
        "w",
        newline="",
    ) as f:
        writer = csv.writer(f)

        writer.writerow([
            "throttle",
            "max_speed_mps",
            "mean_accel_0_1mps",
            "mean_accel_1_2mps",
            "mean_accel_2_3mps",
            "mean_accel_3_4mps",
            "mean_accel_4_5mps",
        ])

        for throttle in THROTTLES:
            run = [
                row
                for row in records
                if abs(
                    row["throttle"]
                    - throttle
                ) < 1e-6
            ]

            speed = np.array([
                row["longitudinal_speed_mps"]
                for row in run
            ])

            accel = np.array([
                row["longitudinal_accel_mps2"]
                for row in run
            ])

            elapsed = np.array([
                row["run_elapsed_s"]
                for row in run
            ])

            valid = elapsed >= 0.15

            speed = speed[valid]
            accel = accel[valid]

            means = []

            for low in range(5):
                mask = (
                    (speed >= float(low))
                    & (speed < float(low + 1))
                )

                if np.any(mask):
                    means.append(
                        float(
                            np.median(
                                accel[mask]
                            )
                        )
                    )
                else:
                    means.append(float("nan"))

            writer.writerow([
                throttle,
                float(np.max(speed)),
                *means,
            ])


def main():
    OUTPUT_DIR.mkdir(
        parents=True,
        exist_ok=True,
    )

    timestamp = datetime.now().strftime(
        "%Y%m%d_%H%M%S"
    )

    raw_path = (
        OUTPUT_DIR
        / f"throttle_sweep_{timestamp}.csv"
    )

    summary_path = (
        OUTPUT_DIR
        / f"throttle_summary_{timestamp}.csv"
    )

    candidate_path = (
        OUTPUT_DIR
        / f"accel_map_lincoln_candidate_{timestamp}.csv"
    )

    client = carla.Client(
        HOST,
        PORT,
    )

    client.set_timeout(10.0)

    world = client.get_world()

    current_map = (
        world.get_map()
        .name
        .split("/")[-1]
    )

    if current_map != "Town05":
        print(
            f"Loading Town05 "
            f"(current={current_map})..."
        )

        world = client.load_world(
            "Town05"
        )

    original_settings = (
        world.get_settings()
    )

    settings = world.get_settings()
    settings.synchronous_mode = True
    settings.fixed_delta_seconds = (
        FIXED_DT
    )

    world.apply_settings(settings)

    vehicle = None

    records = []

    try:
        blueprints = (
            world.get_blueprint_library()
        )

        bp = blueprints.find(
            "vehicle.lincoln.mkz_2020"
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
                "Failed to spawn Lincoln MKZ. "
                "Remove existing vehicle and retry."
            )

        print(
            "Spawned:",
            vehicle.type_id,
        )

        print(
            "Starting throttle sweep..."
        )

        for throttle in THROTTLES:
            print()
            print(
                "=" * 50
            )

            print(
                f"THROTTLE = {throttle:.2f}"
            )

            print(
                "=" * 50
            )

            reset_vehicle(
                world,
                vehicle,
            )

            start_snapshot = (
                world.get_snapshot()
            )

            start_time = (
                start_snapshot
                .timestamp
                .elapsed_seconds
            )

            while True:
                vehicle.apply_control(
                    carla.VehicleControl(
                        throttle=throttle,
                        brake=0.0,
                        steer=0.0,
                        hand_brake=False,
                        manual_gear_shift=True,
                        gear=1,
                    )
                )

                world.tick()

                snapshot = (
                    world.get_snapshot()
                )

                sim_time = (
                    snapshot
                    .timestamp
                    .elapsed_seconds
                )

                elapsed = (
                    sim_time
                    - start_time
                )

                speed = (
                    longitudinal_velocity(
                        vehicle
                    )
                )

                acceleration = (
                    longitudinal_acceleration(
                        vehicle
                    )
                )

                tf = (
                    vehicle.get_transform()
                )

                records.append({
                    "throttle": throttle,
                    "sim_time_s": sim_time,
                    "run_elapsed_s": elapsed,
                    "longitudinal_speed_mps":
                        speed,
                    "longitudinal_accel_mps2":
                        acceleration,
                    "x": tf.location.x,
                    "y": tf.location.y,
                    "yaw_deg":
                        tf.rotation.yaw,
                })

                update_spectator(
                    world,
                    vehicle,
                )

                if (
                    int(elapsed * 10)
                    % 10
                    == 0
                ):
                    pass

                if (
                    elapsed >= MAX_RUN_TIME
                    or speed >= MAX_SPEED
                ):
                    break

            print(
                f"max speed: "
                f"{max(r['longitudinal_speed_mps'] for r in records if abs(r['throttle'] - throttle) < 1e-6):.3f} m/s"
            )

            vehicle.apply_control(
                carla.VehicleControl(
                    throttle=0.0,
                    brake=1.0,
                    steer=0.0,
                    hand_brake=False,
                    manual_gear_shift=True,
                    gear=1,
                )
            )

            tick_n(
                world,
                20,
            )

        with raw_path.open(
            "w",
            newline="",
        ) as f:
            fieldnames = [
                "throttle",
                "sim_time_s",
                "run_elapsed_s",
                "longitudinal_speed_mps",
                "longitudinal_accel_mps2",
                "x",
                "y",
                "yaw_deg",
            ]

            writer = csv.DictWriter(
                f,
                fieldnames=fieldnames,
            )

            writer.writeheader()
            writer.writerows(records)

        write_summary(
            records,
            summary_path,
        )

        build_candidate_map(
            records,
            candidate_path,
        )

        shutil.copy2(
            raw_path,
            OUTPUT_DIR
            / "throttle_sweep_latest.csv",
        )

        shutil.copy2(
            summary_path,
            OUTPUT_DIR
            / "throttle_summary_latest.csv",
        )

        shutil.copy2(
            candidate_path,
            OUTPUT_DIR
            / "accel_map_lincoln_candidate.csv",
        )

        print()
        print("=" * 60)
        print("CALIBRATION COMPLETE")
        print("=" * 60)

        print(
            "Raw log     :",
            raw_path,
        )

        print(
            "Summary     :",
            summary_path,
        )

        print(
            "Candidate map:",
            candidate_path,
        )

        print()
        print(
            "Original accel_map.csv "
            "was NOT modified."
        )

    finally:
        if vehicle is not None:
            vehicle.destroy()

        world.apply_settings(
            original_settings
        )


if __name__ == "__main__":
    main()
