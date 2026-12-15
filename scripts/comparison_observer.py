"""Passive CARLA snapshot and ROS planner evidence for the paired comparison."""

import argparse
from contextlib import ExitStack
import csv
import hashlib
import json
import math
from pathlib import Path
import threading
import time

import carla
import rclpy
from autoware_control_msgs.msg import Control
from tier4_vehicle_msgs.msg import ActuationCommandStamped
from autoware_internal_debug_msgs.msg import Float32MultiArrayStamped, Float64Stamped
from autoware_planning_msgs.msg import Trajectory
from rclpy.node import Node
from project_support.demo_hud_data import yaw_of
from project_support.nmpc.parking import bicycle_steering


def stamp_ns(stamp):
    return stamp.sec * 1_000_000_000 + stamp.nanosec


def write_json(stream, row):
    stream.write(json.dumps(row, allow_nan=False, separators=(",", ":")) + "\n")


def snapshots(world, ego, out, stop, errors):
    writer = csv.writer(out)
    writer.writerow(
        (
            "frame",
            "time_s",
            "x",
            "y",
            "yaw",
            "v",
            "a",
            "lateral_a",
            "wheel_angle_rad",
            "received_monotonic",
            "wheel_angle_exclusion",
            "carla_throttle",
            "carla_brake",
            "carla_steer",
            "carla_gear",
            "bbox_vertices_map_xy",
        )
    )
    try:
        while not stop.is_set():
            snap = world.wait_for_tick(3.0)
            received = time.monotonic()
            actor = snap.find(ego.id)
            if actor is None:
                raise ValueError("Ego missing from CARLA snapshot")
            pose = actor.get_transform()
            yaw = -math.radians(pose.rotation.yaw)
            c, s = math.cos(yaw), math.sin(yaw)
            v, a = actor.get_velocity(), actor.get_acceleration()
            wheel = [
                ego.get_wheel_steer_angle(w)
                for w in (
                    carla.VehicleWheelLocation.FL_Wheel,
                    carla.VehicleWheelLocation.FR_Wheel,
                )
            ]
            angle = None
            wheel_exclusion = "frame_changed"
            control = ego.get_control()
            pedals = (None, None, None, None)
            if world.get_snapshot().frame == snap.frame:
                pedals = (control.throttle, control.brake, control.steer, control.gear)
                try:
                    angle = bicycle_steering(*[-math.radians(value) for value in wheel])
                except ValueError as exc:
                    wheel_exclusion = str(exc)
                else:
                    wheel_exclusion = ""
            writer.writerow(
                (
                    snap.frame,
                    snap.timestamp.elapsed_seconds,
                    pose.location.x,
                    -pose.location.y,
                    yaw,
                    v.x * c - v.y * s,
                    a.x * c - a.y * s,
                    -a.x * s - a.y * c,
                    angle,
                    received,
                    wheel_exclusion,
                    *pedals,
                    json.dumps(
                        [
                            [v.x, -v.y]
                            for v in ego.bounding_box.get_world_vertices(pose)
                        ],
                        allow_nan=False,
                        separators=(",", ":"),
                    ),
                )
            )
    except Exception as exc:
        errors.append(str(exc))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("folder", type=Path)
    folder = parser.parse_args().folder
    folder.mkdir(exist_ok=False)
    client = carla.Client("127.0.0.1", 2000)
    client.set_timeout(5.0)
    world = client.get_world()
    deadline = time.monotonic() + 15.0
    while time.monotonic() < deadline:
        world.wait_for_tick(3.0)
        egos = [
            a
            for a in world.get_actors().filter("vehicle.*")
            if a.attributes.get("role_name") == "ego_vehicle"
        ]
        if len(egos) > 1:
            raise ValueError("Ambiguous CARLA ego")
        if egos and world.get_snapshot().find(egos[0].id):
            ego = egos[0]
            break
    else:
        raise ValueError("No ego in the initialized CARLA snapshot")
    weather = world.get_weather()
    meta = dict(
        world_id=world.id,
        ego_id=ego.id,
        vehicle=ego.type_id,
        map=world.get_map().name,
        physics_step_s=world.get_settings().fixed_delta_seconds,
        weather={
            k: getattr(weather, k)
            for k in dir(weather)
            if not k.startswith("_") and isinstance(getattr(weather, k), (int, float))
        },
    )
    (folder / "meta.json").write_text(json.dumps(meta, indent=2))
    rclpy.init()
    node = Node("controller_comparison_observer", enable_rosout=False)
    with ExitStack() as files:
        frames = files.enter_context((folder / "frames.csv").open("x", newline=""))
        refs = files.enter_context((folder / "planning.jsonl").open("x"))
        stock_refs = files.enter_context((folder / "stock_horizons.jsonl").open("x"))
        diagnostics = files.enter_context((folder / "controller.jsonl").open("x"))
        commands = files.enter_context((folder / "command_chain.jsonl").open("x"))

        def command(msg, stage):
            write_json(
                commands,
                dict(
                    stage=stage,
                    monotonic=time.monotonic(),
                    stamp_ns=stamp_ns(msg.stamp),
                    speed=msg.longitudinal.velocity,
                    accel=msg.longitudinal.acceleration,
                    steer=msg.lateral.steering_tire_angle,
                ),
            )

        for stage, topic in (
            ("nmpc", "/project/nmpc/active/control_cmd"),
            ("gate", "/control/command/control_cmd"),
        ):
            node.create_subscription(
                Control, topic, lambda msg, s=stage: command(msg, s), 20
            )

        def actuation(msg):
            write_json(
                commands,
                dict(
                    stage="converter",
                    monotonic=time.monotonic(),
                    stamp_ns=stamp_ns(msg.header.stamp),
                    throttle=msg.actuation.accel_cmd,
                    brake=msg.actuation.brake_cmd,
                    steer=msg.actuation.steer_cmd,
                ),
            )

        node.create_subscription(
            ActuationCommandStamped, "/control/command/actuation_cmd", actuation, 20
        )

        def reference(msg, stream):
            # Pose/speed are the public planning input before controller-specific resampling.
            pts = [
                [
                    p.pose.position.x,
                    p.pose.position.y,
                    yaw_of(p.pose.orientation),
                    float(p.longitudinal_velocity_mps),
                ]
                for p in msg.points
            ]
            ns = stamp_ns(msg.header.stamp)
            payload = [msg.header.frame_id, ns, pts]
            digest = hashlib.sha256(
                json.dumps(payload, allow_nan=False).encode()
            ).hexdigest()
            write_json(
                stream,
                dict(
                    stamp_ns=ns,
                    ref_id=digest,
                    frame_id=msg.header.frame_id,
                    received=time.monotonic(),
                    points=pts,
                ),
            )

        node.create_subscription(
            Trajectory, "/planning/trajectory", lambda msg: reference(msg, refs), 50
        )
        node.create_subscription(
            Trajectory,
            "/trajectory_follower/debug/resampled_reference_trajectory",
            lambda msg: reference(msg, stock_refs),
            50,
        )

        def diagnostic(msg):
            if len(msg.data) >= 21:
                write_json(
                    diagnostics,
                    dict(
                        kind="osqp",
                        stamp_ns=stamp_ns(msg.stamp),
                        iterations=msg.data[18],
                        runtime_s=msg.data[19],
                    ),
                )

        node.create_subscription(
            Float32MultiArrayStamped,
            "/control/trajectory_follower/lateral/diagnostic",
            diagnostic,
            100,
        )
        for axis in ("lateral", "longitudinal"):
            node.create_subscription(
                Float64Stamped,
                f"/trajectory_follower/{axis}/debug/processing_time_ms",
                lambda m, k=axis: write_json(
                    diagnostics,
                    dict(kind=k, stamp_ns=stamp_ns(m.stamp), duration_ms=m.data),
                ),
                100,
            )
        stop = threading.Event()
        errors = []
        thread = threading.Thread(
            target=snapshots, args=(world, ego, frames, stop, errors)
        )
        thread.start()
        try:
            (folder / "ready").touch(exist_ok=False)
            while rclpy.ok() and not errors and not (folder / "stop").exists():
                rclpy.spin_once(node, timeout_sec=0.1)
        finally:
            stop.set()
            thread.join()
            node.destroy_node()
            if rclpy.ok():
                rclpy.shutdown()
        if errors:
            raise RuntimeError(errors[0])


if __name__ == "__main__":
    main()
