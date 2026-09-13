"""CARLA 연결, Lincoln MKZ 2020 제원 및 차량 상태를 한 번 확인한다."""

from pathlib import Path
import sys

import carla
import yaml

PROJECT_ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(PROJECT_ROOT))

from src.sensing.state_provider import StateProvider


def main():
    with (PROJECT_ROOT / "configs/carla.yaml").open(encoding="utf-8") as file:
        config = yaml.safe_load(file)

    client = carla.Client(config["host"], config["port"])
    client.set_timeout(10.0)
    print(f"Client version: {client.get_client_version()}")
    print(f"Server version: {client.get_server_version()}")
    print(f"Expected version: {config['carla_version']}")

    world = client.get_world()
    current_map = world.get_map()
    print(f"Current map: {current_map.name}")
    if current_map.name.rsplit("/", 1)[-1] != config["town"]:
        raise RuntimeError(f"{config['town']} 맵에서 실행하세요.")

    original_settings = world.get_settings()
    vehicle = None
    try:
        settings = world.get_settings()
        settings.synchronous_mode = True
        settings.fixed_delta_seconds = config["fixed_delta_seconds"]
        world.apply_settings(settings)
        print(f"Fixed delta seconds: {settings.fixed_delta_seconds:.2f} s")

        blueprint = world.get_blueprint_library().find(config["vehicle_blueprint"])
        for spawn_point in current_map.get_spawn_points():
            vehicle = world.try_spawn_actor(blueprint, spawn_point)
            if vehicle is not None:
                break
        if vehicle is None:
            raise RuntimeError("차량을 생성할 수 있는 spawn point가 없습니다.")

        world.tick()
        physics = vehicle.get_physics_control()
        extent = vehicle.bounding_box.extent
        wheels = physics.wheels
        # 바퀴 위치는 cm 단위이므로 앞/뒤 차축 중심 거리를 m로 변환한다.
        front_axle = (wheels[0].position + wheels[1].position) * 0.5
        rear_axle = (wheels[2].position + wheels[3].position) * 0.5
        wheelbase = front_axle.distance(rear_axle) / 100.0
        dimensions = config["dimensions"]

        print(f"Vehicle: {vehicle.type_id} (actor id: {vehicle.id})")
        print(f"Wheelbase: {wheelbase:.4f} m (expected: {config['wheelbase']:.4f} m)")
        print(
            f"Dimensions (L x W x H): "
            f"{2 * extent.x:.3f} x {2 * extent.y:.3f} x {2 * extent.z:.3f} m "
            f"(expected: {dimensions['length']:.3f} x "
            f"{dimensions['width']:.3f} x {dimensions['height']:.3f} m)"
        )
        print(f"Mass: {physics.mass:.1f} kg (expected: {config['mass']} kg)")

        state = StateProvider(vehicle).get_state()
        print(
            f"State: x={state['x']:.3f} m, y={state['y']:.3f} m, "
            f"yaw={state['yaw']:.6f} rad, speed={state['speed']:.3f} m/s"
        )
    finally:
        try:
            if vehicle is not None:
                vehicle.destroy()
        finally:
            world.apply_settings(original_settings)


if __name__ == "__main__":
    main()
