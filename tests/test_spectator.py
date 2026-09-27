"""The chase camera must consume each CARLA frame, independent of ROS timers."""
from pathlib import Path
import sys
import threading
from types import SimpleNamespace
from unittest.mock import Mock

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'ros2_ws/src/project_support'))
carla = pytest.importorskip('carla')
pytest.importorskip('rclpy')
from project_support.carla_spectator_follower import CarlaSpectatorFollower


def follower():
    node = object.__new__(CarlaSpectatorFollower)
    node.world = Mock()
    node.client = Mock()
    node.ego = SimpleNamespace(id=7)
    node.spectator = Mock()
    node.tick_callback_id = 0
    node.last_frame = None
    node.connection_failed = False
    node.camera_lock = threading.Lock()
    node.distance, node.height, node.pitch = 8.0, 3.5, -15.0
    return node


def snapshot(frame, x):
    pose = carla.Transform(carla.Location(x=x, y=10.0), carla.Rotation(yaw=90.0))
    actor = SimpleNamespace(get_transform=lambda: pose)
    return SimpleNamespace(frame=frame, find=lambda actor_id: actor if actor_id == 7 else None)


def test_camera_moves_once_per_snapshot_without_polling_or_ticking_world():
    node = follower()
    for frame in range(10):
        sample = snapshot(frame, frame * 0.2)
        node.update_camera(sample, node.world)
        node.update_camera(sample, node.world)  # Repeated delivery cannot move it twice.
    transforms = [call.args[0] for call in node.spectator.set_transform.call_args_list]
    assert len(transforms) == 10
    assert [t.location.x for t in transforms] == pytest.approx(
        [frame * 0.2 for frame in range(10)], abs=1e-6)
    assert all(t.location.y == pytest.approx(2.0) for t in transforms)
    assert all(t.location.z == pytest.approx(3.5) for t in transforms)
    assert all(t.rotation.yaw == pytest.approx(90.0) for t in transforms)
    assert not node.world.mock_calls


def test_disconnect_unregisters_even_callback_zero_and_ignores_late_frames():
    node = follower()
    world, camera = node.world, node.spectator
    node.disconnect()
    world.remove_on_tick.assert_called_once_with(0)
    node.update_camera(snapshot(1, 1.0), world)
    camera.set_transform.assert_not_called()
    node.disconnect()
    world.remove_on_tick.assert_called_once()


def test_missing_actor_and_camera_failure_can_reconnect():
    node = follower()
    node.update_camera(SimpleNamespace(frame=1, find=lambda actor_id: None), node.world)
    assert node.ego is None
    node.spectator.set_transform.assert_not_called()
    node.ego = SimpleNamespace(id=7)
    node.spectator.set_transform.side_effect = RuntimeError('world reloaded')
    node.update_camera(snapshot(2, 2.0), node.world)
    assert node.connection_failed
    node.disconnect()
    assert not node.connection_failed
