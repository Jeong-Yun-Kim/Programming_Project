"""Presentation contract: identity, real snapshot values, and original evidence."""

import os
from pathlib import Path
from types import SimpleNamespace

from project_support.demo_hud_data import HudData, load_assets
import pytest
import yaml


ROOT = Path(__file__).resolve().parents[1]


def test_recording_layout_preserves_live_identity_and_unavailable_values(monkeypatch):
    """Show actual snapshot numbers and never fabricate Stock scheduler values."""
    os.environ['SDL_VIDEODRIVER'] = 'dummy'
    from project_support.demo_hud_render import HudRenderer
    config = yaml.safe_load((ROOT / 'configs/midterm_demo_stock.yaml').read_text())
    data = HudData(config, load_assets(config, ROOT))
    snapshot = data.snapshot()
    snapshot['controller'] = 'Stock MPC + PID'
    renderer = HudRenderer(config)
    shown = []
    monkeypatch.setattr(renderer, 'text', lambda value, *a, **k: shown.append(str(value)))
    try:
        renderer.render(snapshot)
        assert 'Stock MPC + PID' in shown
        assert 'α' not in shown and 'β' not in shown and 'Solver' not in shown
        assert '--' in shown and 'DATA UNAVAILABLE' in shown
        shown.clear()
        snapshot['controller'] = 'Context-Adaptive NMPC'
        snapshot['adaptive'] = {'alpha': .72, 'beta': .19, 'solver_time_ms': 8.4,
                                'segment_id': 3}
        renderer.render(snapshot)
        assert 'Context-Adaptive NMPC' in shown
        assert all(value in shown for value in ('α', 'β', '0.72', '0.19', '8.4 ms', '3'))
    finally:
        renderer.close()


def test_demo_conditions_identical_except_title_and_capture_destination():
    """Keep both modes' camera and graphics configuration identical."""
    a, b = [yaml.safe_load((ROOT / f'configs/midterm_demo_{mode}.yaml').read_text())
            for mode in ('adaptive', 'stock')]
    for config in (a, b):
        config['hud'].pop('title')
        config['recording'].pop('directory')
    assert a == b


@pytest.mark.parametrize('mode', ['adaptive', 'stock'])
@pytest.mark.parametrize('color', ['RED', 'GREEN'])
@pytest.mark.parametrize('distance', [8.01, 8.0, 7.0])
def test_filming_signal_range_live_message_and_scaled_window(monkeypatch, mode, color, distance):
    """Gate only display distance while preserving ROS colors and freshness."""
    from autoware_perception_msgs.msg import (
        TrafficLightElement, TrafficLightGroup, TrafficLightGroupArray)
    from project_support.demo_hud import DemoHudNode, load_config
    from project_support.demo_hud_render import HudRenderer
    from project_support.traffic_signal_mapping import project

    monkeypatch.setenv('SDL_VIDEODRIVER', 'dummy')
    config = load_config(ROOT / f'configs/midterm_demo_{mode}.yaml')
    now = [10.0]
    data = HudData(config, load_assets(config, ROOT), clock=lambda: now[0])
    data.log_event({'command': 'begin', 'token': 'display-test',
                    'controller': 'nmpc_active' if mode == 'adaptive' else 'stock',
                    'scenario': 'full_mission_01_validation'})
    data.log_event({'command': 'record', 'token': 'display-test'})
    stop = data.assets['signals'][0]
    pose = stop['carla_stop_pose']
    stop_s = project(pose, data.assets['candidate']['reference_path'])['s_m']
    data.odometry((pose['x'], pose['y'], pose['yaw']), 0.0, 1.0)
    data.carla({'epoch': (1, 1), 'front_s': stop_s - distance, 'gear': 'D'})
    data.put('engage', True)
    data.put('signal_status', {'ready': True})
    if mode == 'adaptive':
        data.put('nmpc_context', {
            'weight_mode': 'adaptive', 'alpha': .72, 'beta': .19,
            'solver_time_ms': 8.4, 'segment_id': 3})
    msg = TrafficLightGroupArray(traffic_light_groups=[TrafficLightGroup(
        traffic_light_group_id=stop['publish_id'], elements=[TrafficLightElement(
            color=getattr(TrafficLightElement, color),
            status=TrafficLightElement.SOLID_ON, confidence=1.0)])])
    DemoHudNode.on_signals(SimpleNamespace(data=data), msg)
    renderer = HudRenderer(config)
    shown = []
    original_text = renderer.text

    def capture_text(value, *args, **kwargs):
        shown.append(str(value))
        return original_text(value, *args, **kwargs)

    monkeypatch.setattr(renderer, 'text', capture_text)
    try:
        snapshot = data.snapshot()
        assert renderer.render(snapshot).get_size() == (1152, 648)
        assert renderer.canvas.get_size() == (1920, 1080)
        assert (snapshot['signal'] is not None) == (distance <= 8.0)
        assert ('SIGNAL' in shown) == (distance <= 8.0)
        assert (color in shown) == (distance <= 8.0)
        if mode == 'adaptive':
            assert snapshot['adaptive']['alpha'] == .72
            assert snapshot['adaptive']['beta'] == .19
            assert all(text in shown for text in ('α', 'β', '0.72', '0.19', '8.4 ms'))
        else:
            assert snapshot['adaptive'] is None
            assert 'α' not in shown and 'β' not in shown
            data.parking_event('PARKING')
            assert data.snapshot()['controller'] == 'Parking follower'
        now[0] += config['hud']['stale_s'] + .01
        assert data.snapshot()['signal'] is None
        assert data.snapshot()['adaptive'] is None
    finally:
        renderer.close()
