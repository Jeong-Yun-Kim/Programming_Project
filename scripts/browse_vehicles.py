import carla
import math

client = carla.Client("localhost", 2000)
client.set_timeout(10.0)

world = client.get_world()
blueprints = world.get_blueprint_library()

# vehicle.* 전부
vehicles = sorted(
    blueprints.filter("vehicle.*"),
    key=lambda bp: bp.id
)

spawn_points = world.get_map().get_spawn_points()
spectator = world.get_spectator()

print(f"\n총 {len(vehicles)}개 차량")
print("Enter : 다음")
print("p     : 이전")
print("q     : 종료\n")

index = 0
actor = None


def spawn_vehicle(bp):
    """여러 spawn point를 시도해서 차량 생성."""
    for transform in spawn_points[:20]:
        # 조금 위에서 생성
        transform.location.z += 0.3

        actor = world.try_spawn_actor(bp, transform)

        if actor is not None:
            return actor

    return None


def move_camera(actor):
    """차량 크기에 맞춰 spectator 배치."""
    transform = actor.get_transform()
    bbox = actor.bounding_box

    # 차량 크기에 따라 카메라 거리 결정
    size = max(
        bbox.extent.x,
        bbox.extent.y,
        bbox.extent.z
    )

    distance = max(6.0, size * 4.0)
    height = max(2.5, size * 1.5)

    yaw = math.radians(transform.rotation.yaw)

    location = carla.Location(
        x=transform.location.x - distance * math.cos(yaw),
        y=transform.location.y - distance * math.sin(yaw),
        z=transform.location.z + height
    )

    rotation = carla.Rotation(
        pitch=-15.0,
        yaw=transform.rotation.yaw,
        roll=0.0
    )

    spectator.set_transform(
        carla.Transform(location, rotation)
    )


try:
    while True:

        # 기존 차량 삭제
        if actor is not None:
            actor.destroy()
            actor = None

        bp = vehicles[index]

        actor = spawn_vehicle(bp)

        print("\n" + "=" * 60)
        print(f"[{index + 1}/{len(vehicles)}]")
        print(bp.id)

        if actor is None:
            print("Spawn 실패")
        else:
            # 구경용이라 물리 끄기
            actor.set_simulate_physics(False)

            move_camera(actor)

            if bp.has_attribute("number_of_wheels"):
                print(
                    "Wheels:",
                    bp.get_attribute("number_of_wheels")
                )

            if bp.has_attribute("generation"):
                print(
                    "Generation:",
                    bp.get_attribute("generation")
                )

        command = input("\n> ").strip().lower()

        if command == "q":
            break

        elif command == "p":
            index = (index - 1) % len(vehicles)

        else:
            index = (index + 1) % len(vehicles)

finally:
    if actor is not None:
        actor.destroy()

    print("\nVehicle browser 종료")
