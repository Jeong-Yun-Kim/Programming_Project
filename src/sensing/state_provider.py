"""CARLA 차량의 위치, 방향, 종방향 속도를 제공한다."""

import math

import carla


class StateProvider:
    def __init__(self, vehicle: carla.Vehicle):
        self.vehicle = vehicle

    def get_state(self) -> dict[str, float]:
        """CARLA 좌표계의 x/y(m), yaw(rad), speed(m/s)를 반환한다.

        speed는 차량 전방 속도가 양수, 후방 속도가 음수인 종방향 속도다.
        """
        transform = self.vehicle.get_transform()
        velocity = self.vehicle.get_velocity()
        forward = transform.get_forward_vector()
        speed = (
            velocity.x * forward.x
            + velocity.y * forward.y
            + velocity.z * forward.z
        )
        return {
            "x": transform.location.x,
            "y": transform.location.y,
            "yaw": math.radians(transform.rotation.yaw),
            "speed": speed,
        }
