"""Installed message conversion and deterministic reference-path sampling."""
import math
from pathlib import Path
import sys
import time
from types import SimpleNamespace

import carla
import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]/'ros2_ws/src/project_support'))
from project_support.carla_ground_truth_objects import make_object, object_uuid
from project_support.npc_scenario import pose_at, drive_npc, ReferenceProjection, restored_zero_sample
from project_support.traffic_signal_mapping import project


def test_actual_box_center_and_body_twist_reflect_y_axis():
    actor = SimpleNamespace(id=12, bounding_box=carla.BoundingBox(
        carla.Location(x=.2, z=.7), carla.Vector3D(2.45, .92, .75)))
    state = SimpleNamespace(
        get_transform=lambda: carla.Transform(carla.Location(10., -20., .1), carla.Rotation(yaw=-90.)),
        get_velocity=lambda: carla.Vector3D(0., -2., 0.),
        get_acceleration=lambda: carla.Vector3D(0., -1., 0.),
        get_angular_velocity=lambda: carla.Vector3D())
    snapshot = SimpleNamespace(find=lambda _: state)
    obj = make_object(actor, snapshot, 123)
    k = obj.kinematics
    p = k.initial_pose_with_covariance.pose
    assert [p.position.x, p.position.y, p.position.z] == pytest.approx([10., 20.2, .8], abs=1e-5)
    assert p.orientation.z == pytest.approx(math.sqrt(.5))
    assert k.initial_twist_with_covariance.twist.linear.x == pytest.approx(2.)
    assert k.initial_twist_with_covariance.twist.linear.y == pytest.approx(0., abs=1e-6)
    assert k.initial_acceleration_with_covariance.accel.linear.x == pytest.approx(1.)
    assert obj.shape.dimensions.x == pytest.approx(4.9)
    assert obj.shape.dimensions.y == pytest.approx(1.84)
    assert k.predicted_paths[0].path[-1].position.y == pytest.approx(30.2, abs=1e-5)
    assert list(obj.object_id.uuid) == object_uuid(123, 12)
    assert object_uuid(123, 12) != object_uuid(124, 12)
    assert object_uuid(123, 12) != object_uuid(123, 13)


def test_reference_interpolation_uses_distance_and_wraps_yaw():
    path = [dict(x=0., y=0., z=.1, yaw=math.radians(179)),
            dict(x=3., y=4., z=.3, yaw=math.radians(-179))]
    p = pose_at(path, 2.5)
    assert [p[k] for k in ('x', 'y', 'z', 'yaw')] == pytest.approx([1.5, 2., .2, math.pi])


def test_npc_controller_never_controls_ego():
    with pytest.raises(ValueError, match='cannot own ego'):
        drive_npc(SimpleNamespace(attributes={'role_name': 'ego_vehicle'}), [], 2., carla)


def test_batch_projection_matches_existing_route_geometry():
    path = [dict(x=0., y=0.), dict(x=0., y=20.), dict(x=15., y=30.), dict(x=40., y=30.)]
    points = [[-.2, 5.], [3., 22.], [16., 30.4], [39., 29.], [50., 30.]]
    expected = [project(dict(x=x, y=y), path)['s_m'] for x, y in points]
    assert ReferenceProjection(path).distances(points) == pytest.approx(expected)


def test_manager_waits_for_initial_actor_cache_without_ticking_world(monkeypatch):
    from project_support.baseline_manager import BaselineManager
    ready = []
    actor = SimpleNamespace(attributes={'role_name': 'ego_vehicle'}, type_id='vehicle.lincoln.mkz_2020',
        get_velocity=lambda: carla.Vector3D(), set_target_velocity=lambda _: None,
        set_target_angular_velocity=lambda _: None)
    def actors():
        assert ready == [1.0]
        return SimpleNamespace(filter=lambda _: [actor])
    world = SimpleNamespace(get_snapshot=lambda: SimpleNamespace(frame=0),
        wait_for_tick=lambda timeout: ready.append(timeout), get_actors=actors,
        get_map=lambda: SimpleNamespace(name='Town05'))
    client = SimpleNamespace(set_timeout=lambda _: None, get_world=lambda: world)
    monkeypatch.setattr(carla, 'Client', lambda *_: client)
    node = SimpleNamespace(gate_engaged=False, world=None, mode='rviz', odom_wall=time.monotonic(),
        odom=SimpleNamespace(twist=SimpleNamespace(twist=SimpleNamespace(linear=SimpleNamespace(x=0.)))),
        config={'carla_host': 'localhost', 'carla_port': 2000}, scenario={'vehicle': actor.type_id},
        ros_time=lambda: 10.)
    BaselineManager.reset_vehicle(node)
    assert node.vehicle is actor


def test_resume_requires_shared_future_location_without_extrapolating_history():
    old = [(25., 0.), (26., 0.), (27., 0.), (28., 0.)]
    assert restored_zero_sample(old, [(25., 2.), (26., .25), (27., 1.2)], 26.5) == (27., 1.2)
    assert restored_zero_sample(old, [(25., 2.), (26., .25), (27., 0.)], 26.5) is None
    assert restored_zero_sample(old, [(30., 2.)], 29.) is None
