"""Single-writer parking takeover and failure braking in installed interface."""
import carla
import pytest
from autoware_vehicle_msgs.msg import Engage
from std_msgs.msg import Float64MultiArray
from std_srvs.srv import SetBool
from tier4_vehicle_msgs.msg import ActuationCommandStamped

from test_steering_reset_interface import interface


def parking_interface():
    node = interface()
    node.ego_actor.get_control.return_value = carla.VehicleControl(gear=1)
    response = node.parking_mode_callback(SetBool.Request(data=True), SetBool.Response())
    assert response.success
    return node


def test_road_commands_cannot_override_parking_and_duplicate_takeover_rejected():
    node = parking_interface()
    response = node.parking_mode_callback(SetBool.Request(data=True), SetBool.Response())
    assert not response.success
    node.parking_command_callback(Float64MultiArray(data=[.2, 0., .1, 1.]))
    stock = ActuationCommandStamped()
    stock.actuation.accel_cmd, stock.actuation.steer_cmd = .9, -.9
    node.control_callback(stock)
    control = node.run_step({}, 10.05)
    assert control.throttle == pytest.approx(.2)
    assert control.gear == 1
    node.ego_actor.apply_control.assert_not_called()


def test_lost_parking_commands_brake_without_releasing_ownership():
    node = parking_interface()
    node.parking_command_callback(Float64MultiArray(data=[.2, 0., .1, 1.]))
    node.parking_command_wall -= 2.
    control = node.run_step({}, 10.05)
    assert control.throttle == 0 and control.brake == 1.
    assert node.parking_active


def test_reverse_requires_measured_standstill_and_brake():
    node = parking_interface()
    node.ego_actor.get_velocity.return_value = carla.Vector3D(.2, 0., 0.)
    node.parking_command_callback(Float64MultiArray(data=[0., 1., 0., -1.]))
    assert node.parking_fault
    control = node.run_step({}, 10.05)
    assert control.gear == 1 and control.brake == 1.
    response = node.parking_mode_callback(SetBool.Request(data=False), SetBool.Response())
    assert not response.success
    node = parking_interface()
    node.parking_command_callback(Float64MultiArray(data=[0., 1., 0., -1.]))
    control = node.run_step({}, 10.05)
    assert control.reverse and control.gear == -1 and control.brake == 1.


def test_unexpected_road_engage_latches_parking_brake():
    node = parking_interface()
    node.parking_command_callback(Float64MultiArray(data=[.2, 0., .1, 1.]))
    node.reset_engage_callback(Engage(engage=True))
    control = node.run_step({}, 10.05)
    assert node.parking_active and control.throttle == 0 and control.brake == 1.
