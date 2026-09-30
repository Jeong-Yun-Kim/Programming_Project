"""Exercise the installed interface's preparation mode without CARLA/DDS."""
import threading
import time
from types import SimpleNamespace
from unittest.mock import Mock

import carla
import pytest
from autoware_vehicle_msgs.msg import Engage
from std_srvs.srv import SetBool
from tier4_vehicle_msgs.msg import ActuationCommandStamped

from autoware_carla_interface.carla_ros import carla_ros2_interface


def interface():
    node = object.__new__(carla_ros2_interface)
    node._state_lock = threading.Lock()
    node.steering_reset_active = False
    node.reset_gate_engaged = False
    node.reset_gate_wall = time.monotonic()
    node.ego_actor = Mock()
    node.ego_actor.get_velocity.return_value = carla.Vector3D()
    node.physics_control = SimpleNamespace(steering_curve=[carla.Vector2D(0., 1.),
                                                         carla.Vector2D(10., 1.)])
    node.timestamp = 10.
    node.prev_timestamp = 10.
    node.prev_steer_output = 0.5
    node.tau = 0.2
    node.current_control = carla.VehicleControl(steer=0.5)
    node.clock_publisher = Mock()
    node.apply_light_state = Mock()
    node.ego_status = Mock()
    return node


def reset(node, enabled):
    return node.steering_reset_callback(SetBool.Request(data=enabled), SetBool.Response())


@pytest.mark.parametrize('condition', ['engaged', 'stale_gate', 'moving', 'no_actor'])
def test_reset_rejects_unsafe_preparation(condition):
    node = interface()
    if condition == 'engaged':
        node.reset_gate_engaged = True
    elif condition == 'stale_gate':
        node.reset_gate_wall -= 1.
    elif condition == 'moving':
        node.ego_actor.get_velocity.return_value = carla.Vector3D(0.1, 0., 0.)
    else:
        node.ego_actor = None
    assert not reset(node, True).success
    assert not node.steering_reset_active
    assert reset(node, False).success  # Release must always be possible.


def test_competing_commands_cannot_override_neutral_and_stock_resumes():
    node = interface()
    assert reset(node, True).success
    command = ActuationCommandStamped()
    command.actuation.accel_cmd = 0.7
    command.actuation.steer_cmd = -0.5
    # The same actuation command that previously won every tick now has no
    # effect in preparation. The existing 0.2 s steering model still settles.
    angles = []
    for tick in range(1, 31):
        node.control_callback(command)
        control = node.run_step({}, 10. + tick*0.05)
        angles.append(control.steer)
        assert control.throttle == 0. and control.brake == 1.
    assert 0. < angles[0] < 0.5
    assert all(a > b for a, b in zip(angles, angles[1:]))
    assert abs(angles[-1]) < 0.001
    node.ego_actor.apply_control.assert_not_called()  # SensorLoop remains the only writer.
    assert reset(node, False).success
    node.timestamp += 0.05
    node.control_callback(command)
    expected = node.current_control
    assert node.run_step({}, node.timestamp) is expected
    assert expected.throttle == pytest.approx(0.7)
    assert expected.steer > angles[-1]


def test_unexpected_engage_exits_preparation():
    node = interface()
    assert reset(node, True).success
    node.reset_engage_callback(Engage(engage=True))
    assert not node.steering_reset_active
    assert not reset(node, True).success
