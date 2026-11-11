"""Offline HUD parity, source freshness, ownership and rendering regressions."""

import ast
import importlib.util
import math
import os
from pathlib import Path
import signal
import subprocess
import sys
import time
from types import SimpleNamespace as NS

import numpy as np
import pytest
import yaml

ROOT = Path(__file__).resolve().parents[1]
PACKAGE = ROOT / 'ros2_ws/src/project_support/project_support'
sys.path.insert(0, str(PACKAGE.parent))
from project_support.demo_hud_carla import (  # noqa: E402,I100
    actor_box, CarlaViewer, LatestFrame, OwnedSensors)
from project_support.demo_hud_data import (  # noqa: E402,I100
    evaluated_motion, HudData, load_assets, progress, resolve_phase, tracking)


@pytest.fixture
def config():
    return yaml.safe_load((ROOT / 'configs/demo_hud.yaml').read_text())


@pytest.fixture
def data(config):
    return HudData(config, load_assets(config, ROOT))


def test_adaptive_context_is_live_and_expires(config):
    clock = [10.0]
    data = HudData(config, load_assets(config, ROOT), clock=lambda: clock[0])
    data.put('nmpc_context', {
        'weight_mode': 'adaptive', 'alpha': .7, 'beta': .2,
        'solver_time_ms': 8., 'reference_v': -.4, 'e_y': .03})
    live = data.snapshot()
    assert live['controller'] == 'Context-Adaptive NMPC'
    assert live['adaptive']['alpha'] == .7 and live['adaptive']['beta'] == .2
    assert live['target'] == -.4 and live['cte'] == .03
    clock[0] += config['hud']['stale_s'] + 1
    assert data.snapshot()['adaptive'] is None


def load_analyzer():
    spec = importlib.util.spec_from_file_location(
        'hud_evaluation_parity', ROOT / 'scripts/analyze_experiment.py')
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def test_completed_controller_identity_retained_but_live_values_expire(config):
    clock = [10.0]
    data = HudData(config, load_assets(config, ROOT), clock=lambda: clock[0])
    begin(data)
    goal = data.assets['parking']['goal_pose']
    data.put('nmpc_context', {'weight_mode': 'adaptive', 'alpha': .4, 'beta': 1.})
    data.parking_event('PARKED')
    clock[0] += config['hud']['stale_s'] + 1
    data.carla({'epoch': (1, 2), 'pose': (goal['x'], goal['y'], goal['yaw'])})
    view = data.snapshot()
    assert view['phase'] == 'PARKED'
    assert view['controller'] == 'Context-Adaptive NMPC'
    assert view['adaptive'] is None
    begin(data, token='next')
    assert data.snapshot()['controller'] == 'Stock MPC + PID'


def test_nmpc_handoff_without_live_context_never_claims_stock(config):
    """Identity must not switch to the Stock follower during NMPC preparation."""
    data = HudData(config, load_assets(config, ROOT))
    data.log_event({'token': 'nmpc', 'command': 'begin', 'controller': 'nmpc_active'})
    data.put('nmpc_context', {'weight_mode': 'adaptive', 'alpha': .4, 'beta': 0.})
    data.parking_event('WAIT_STOP')
    data.parking_event('PARKING')
    view = data.snapshot()
    assert view['controller'] == 'NMPC ACTIVE'
    assert view['adaptive'] is None
    assert view.get('target') is None
    data.put('nmpc_context', {'weight_mode': 'adaptive', 'alpha': .7, 'beta': 0.})
    assert data.snapshot()['controller'] == 'Context-Adaptive NMPC'


@pytest.mark.parametrize('arguments,expected', [
    ({}, ('--', '--', False)),
    ({'parking': 'PARKED'}, ('PARKED', 'COMPLETE', False)),
    ({'parking': 'PARKING'}, ('PARKING', 'RUNNING', False)),
    ({'parking': 'PARKING_FAILED', 'engaged': True}, ('FAILED', 'FAILED', False)),
    ({'event': {'status': 'failed'}, 'parking': 'PARKED'}, ('FAILED', 'FAILED', False)),
    ({'event': {'command': 'begin'}}, ('READY', 'PREPARING', False)),
    ({'engaged': True}, ('ROAD', 'RUNNING', True)),
    ({'engaged': True, 'lead_near': True}, ('NPC FOLLOW', 'RUNNING', True)),
    ({'engaged': True, 'signal_near': True, 'lead_near': True}, ('SIGNAL', 'RUNNING', True)),
    ({'engaged': True, 'parking': 'ROAD_DRIVING', 'approach_near': True},
     ('PARKING APPROACH', 'RUNNING', True)),
    ({'engaged': False, 'signal_near': True}, ('--', 'DISENGAGED', False)),
])
def test_phase_sources(arguments, expected):
    assert resolve_phase(**arguments) == expected


def test_progress_projection_and_degenerate_path():
    route = [{'x': 0, 'y': 0}, {'x': 10, 'y': 0}, {'x': 10, 'y': 20}]
    assert progress((12, 10, 0), route) == pytest.approx(
        {'s': 20, 'total': 30, 'ratio': 2 / 3, 'error': 2})
    assert progress((-100, 0, 0), route)['ratio'] == 0
    assert progress((10, 100, 0), route)['ratio'] == 1
    assert progress((0, 0, 0), [route[0], route[0]]) is None
    assert progress((0, 0, 0), []) is None


def test_tracking_matches_baseline_logger():
    pytest.importorskip('rclpy')
    from project_support.baseline_logger import BaselineLogger
    records = []
    refs = [{'x': 2, 'y': 3, 'yaw': math.pi / 2, 'speed': 4.2},
            {'x': 30, 'y': 60, 'yaw': 0, 'speed': 3}]
    points = []
    for p in refs:
        points.append(NS(pose=NS(position=NS(x=p['x'], y=p['y']),
                                 orientation=NS(x=0, y=0, z=math.sin(p['yaw'] / 2),
                                                w=math.cos(p['yaw'] / 2))),
                         longitudinal_velocity_mps=p['speed'], acceleration_mps2=0,
                         front_wheel_angle_rad=0))
    logger = NS(trajectory=NS(points=points), recording=True, csv_file=NS(flush=lambda: None),
                first_ros_time=0., managed_run=False, last_ros_time=None, acceleration=None,
                steering=None, control=None, goal_x=0, goal_y=0, goal_yaw=0,
                controller_name='stock', writer=NS(writerow=records.append), row_count=0,
                metadata=None, raw_acceleration=lambda: (math.nan, math.nan))
    logger.find_nearest_reference = lambda x, y: BaselineLogger.find_nearest_reference(
        logger, x, y)
    pose = (4, 6, -math.pi + .1)
    msg = NS(header=NS(stamp=NS(sec=1, nanosec=0)),
             pose=NS(pose=NS(position=NS(x=pose[0], y=pose[1]),
                             orientation=NS(x=0, y=0, z=math.sin(pose[2] / 2),
                                            w=math.cos(pose[2] / 2)))),
             twist=NS(twist=NS(linear=NS(x=2, y=0), angular=NS(z=0))))
    BaselineLogger.on_odometry(logger, msg)
    hud = tracking(pose, refs)
    assert hud['cte'] == pytest.approx(records[0][19])
    assert hud['yaw_error'] == pytest.approx(records[0][20])
    assert hud['target'] == records[0][16]
    assert tracking(pose, []) == {}


@pytest.mark.parametrize('kind', ['ramp', 'spike', 'gap', 'nan', 'irregular'])
def test_motion_matches_offline_evaluator(kind):
    analyzer = load_analyzer()
    t = np.arange(200) * .05
    values = 2 * t + np.sin(t)
    if kind == 'spike':
        values[-14] = 5000
    elif kind == 'gap':
        t = np.r_[t[:160], t[180:]]
        values = np.r_[values[:160], values[180:]]
    elif kind == 'nan':
        values[-15:] = np.nan
    elif kind == 'irregular':
        t[1::2] += .012
    grid = np.arange(t[0], t[-1] + .005, .05)
    acceleration = analyzer.filter_acceleration(analyzer.resample(t, values, grid))
    jerk = analyzer.derivative(acceleration, .05)
    actual = evaluated_motion(list(zip(t, values)), t[0])
    for value, reference in zip(actual, (acceleration[-9], jerk[-9])):
        assert value is None if np.isnan(
            reference) else value == pytest.approx(reference, abs=1e-10)
    # A short startup window cannot pretend to have a converged live metric.
    assert evaluated_motion(list(zip(t[:8], values[:8])), t[0]) == (None, None)


def begin(data, scenario='full_mission_01_validation', token='one'):
    data.log_event({'command': 'begin', 'token': token,
                   'controller': 'stock', 'scenario': scenario})
    data.log_event({'command': 'record', 'token': token})


def test_snapshot_unknown_stale_and_isolated(config):
    now = [10.0]
    data = HudData(config, load_assets(config, ROOT), clock=lambda: now[0])
    initial = data.snapshot()
    assert initial['phase'] == '--' and initial['controller'] == '--'
    assert initial['adaptive'] is None and initial['collisions'] is None
    begin(data, 'curve_01')
    trajectory = [{'x': 1, 'y': 0, 'yaw': 0, 'speed': 4, 'z': 0}]
    data.put('trajectory', trajectory)
    data.put('acceleration', .1)
    data.put('engage', True)
    data.odometry((1, 2, .1), 3, 0)
    snapshot = data.snapshot()
    assert snapshot['controller'] == 'Stock MPC + PID' and snapshot['speed'] == 3
    assert snapshot['cte'] == 2 and snapshot['target'] == 4
    snapshot['trajectory'][0]['x'] = 999
    assert data.snapshot()['trajectory'][0]['x'] == 1
    now[0] += 2
    stale = data.snapshot()
    assert stale['speed'] is None and stale['phase'] == '--' and 'cte' not in stale
    assert stale['gear'] is None and stale['lead_gap'] is None


def test_new_run_and_clock_reset_clear_terminal_state(data):
    begin(data)
    data.parking_event('PARKED')
    begin(data, token='two')
    assert data.parking is None
    data.put('trajectory', [{'x': 0, 'y': 0, 'yaw': 0, 'speed': 1}])
    data.odometry((0, 0, 0), 1, 100)
    data.parking_event('PARKED')
    data.odometry((0, 0, 0), 0, 1)
    assert data.parking is None and data.metadata == {} and len(data.samples) == 0


def test_preparing_run_hides_previous_road_tracking(data):
    data.log_event({'command': 'begin', 'token': 'reset', 'controller': 'stock'})
    data.put('trajectory', [{'x': 0, 'y': 0, 'yaw': 0, 'speed': 4}])
    data.odometry((0, 30, 1), 0, 0)
    snapshot = data.snapshot()
    assert snapshot['phase'] == 'READY'
    assert 'cte' not in snapshot and 'target' not in snapshot
    assert snapshot['trajectory'] == []
    assert snapshot['acceleration'] is None and snapshot['jerk'] is None


def test_latched_engage_survives_quiet_live_publisher_but_not_dead_owner(config):
    now = [0.]
    data = HudData(config, load_assets(config, ROOT), clock=lambda: now[0])
    begin(data)
    data.put('engage', True)
    now[0] = 10.
    data.put('engage_alive', True)
    data.odometry((0, 0, 0), 1, 10.)
    assert data.snapshot()['phase'] == 'ROAD'
    data.put('engage_alive', False)
    assert data.snapshot()['phase'] == '--'
    data.parking_event('PARKING')
    data.put('parking_alive', False)
    assert data.snapshot()['phase'] == '--'
    data.log_event({'token': 'one', 'command': 'finish', 'status': 'failed'})
    now[0] += 10
    assert data.snapshot()['phase'] == 'FAILED'


def test_signal_parking_target_and_no_historical_success(data):
    begin(data)
    assert data.snapshot()['phase'] != 'PARKED'
    goal = data.assets['parking']['goal_pose']
    scene = yaml.safe_load((ROOT / data.config['reference']['parking_scene_file']).read_text())
    assert goal == scene['parking_scene']['target']['pose']
    route = data.assets['candidate']['reference_path']
    stop = data.assets['signals'][0]
    from project_support.traffic_signal_mapping import project
    s = project(stop['carla_stop_pose'], route)['s_m']
    p = stop['carla_stop_pose']
    data.odometry((p['x'], p['y'], p['yaw']), 0, 0)
    data.put('engage', True)
    data.put('signals', {stop['publish_id']: 'RED'})
    data.put('signal_status', {'ready': True})
    data.carla({'epoch': (1, 2), 'front_s': s - 7.3,
               'pose': (p['x'], p['y'], p['yaw']), 'collisions': 0})
    view = data.snapshot()
    assert view['signal'] == {'id': '2413', 'color': 'RED', 'distance': pytest.approx(7.3)}
    assert view['phase'] == 'SIGNAL'
    data.put('signal_status', {'ready': False})
    assert data.snapshot()['signal'] is None
    data.carla({'epoch': (1, 2), 'pose': (
        goal['x'] + .2, goal['y'], goal['yaw'] + .02), 'gear': 'D', 'collisions': 0})
    data.put('trajectory', [{'x': 0, 'y': 0, 'yaw': 0, 'speed': 1}])
    data.parking_event('PARKED')
    view = data.snapshot()
    assert view['phase'] == 'PARKED'
    assert view['trajectory'] == [] and 'target' not in view
    assert view['parking_distance'] == pytest.approx(.2)
    assert view['parking_yaw'] == pytest.approx(.02)
    data.carla({'epoch': (1, 3), 'pose': (0, 0, 0)})
    assert data.snapshot()['phase'] == '--' and data.metadata == {}


class FakeSensor:

    def __init__(self, identity=1, type_id='sensor.camera.rgb', fail_once=False):
        self.id, self.type_id = identity, type_id
        self.is_alive = True
        self.stopped = self.destroyed = 0
        self.fail_once = fail_once

    def stop(self):
        self.stopped += 1

    def destroy(self):
        if self.fail_once:
            self.fail_once = False
            raise RuntimeError('temporary RPC loss')
        self.destroyed += 1
        self.is_alive = False
        return True


def test_cleanup_ownership_partial_failure_and_idempotence():
    sensors = OwnedSensors()
    camera = sensors.add(FakeSensor(fail_once=True))
    collision = sensors.add(FakeSensor(2, 'sensor.other.collision'))
    ego = FakeSensor(3, 'vehicle.lincoln.mkz_2020')
    with pytest.raises(ValueError):
        sensors.add(ego)
    with pytest.raises(ValueError):
        sensors.release(ego)
    assert sensors.close()
    assert collision.destroyed == 1 and ego.destroyed == 0
    assert sensors.close() == []
    assert camera.destroyed == 1 and sensors.close() == []


def test_latest_camera_frame_is_bounded():
    slot = LatestFrame()
    for i in range(100):
        slot.put(i)
    assert slot.get()[1] == 99
    slot.clear()
    assert slot.get() is None


@pytest.mark.parametrize('error,retained', [
    ('time-out of 2000ms while waiting for the simulator', True),
    ('World or ego changed; rediscovering', False),
])
def test_camera_timeout_retains_sensor_but_world_change_releases(config, data, error, retained):
    """A delayed RPC retains sensors; a changed world releases them."""
    worker = CarlaViewer(config, data, log=lambda _: None, carla_api=NS())
    sensor = worker.owned.add(FakeSensor())
    worker.camera, worker.world = sensor, NS(id=1)
    worker.ego = NS(is_alive=True)
    worker.last_inventory = time.monotonic()

    def observe(_):
        raise RuntimeError(error)

    def retry_wait(_):
        assert (sensor.destroyed == 0) == retained
        worker.stop_event.set()

    worker.observe = observe
    worker.stop_event.wait = retry_wait
    worker.run()
    assert sensor.destroyed == 1 and worker.cleanup_errors == []


def test_worker_cleanup_on_partial_sensor_setup_failure(config, data):
    worker = CarlaViewer(config, data, log=lambda message: None, carla_api=NS())
    sensor = FakeSensor()

    def broken_connect():
        worker.owned.add(sensor)
        raise ValueError('failure after spawn, before listen')

    worker.connect = broken_connect
    worker.start()
    worker.join(timeout=2)
    assert not worker.is_alive()
    assert sensor.destroyed == 1 and worker.cleanup_errors == []


def test_hud_has_no_control_or_world_mutation_calls():
    forbidden = {'create_publisher', 'create_client', 'publish', 'apply_control', 'apply_batch',
                 'apply_batch_sync', 'tick', 'wait_for_tick', 'apply_settings', 'load_world',
                 'reload_world', 'set_synchronous_mode', 'set_state', 'freeze', 'set_transform',
                 'set_autopilot', 'set_simulate_physics', 'set_target_velocity', 'get_spectator',
                 'enable_environment_objects', 'set_velocity', 'set_angular_velocity'}
    for path in PACKAGE.glob('demo_hud*.py'):
        tree = ast.parse(path.read_text())
        for node in ast.walk(tree):
            if isinstance(node, ast.Call) and isinstance(node.func, ast.Attribute):
                method = node.func.attr
                # pygame Clock.tick is a UI frame limiter, never CARLA.
                if method == 'tick' and ast.unparse(node.func.value) == 'clock':
                    continue
                if method == 'set_transform':
                    # Only the explicitly owned RGB sensor may change viewpoint.
                    assert path.name == 'demo_hud_carla.py'
                    assert ast.unparse(node.func.value) == 'self.camera'
                    continue
                assert method not in forbidden, (path.name, node.lineno, method)
                if method == 'destroy':
                    assert path.name == 'demo_hud_carla.py'
                    assert ast.unparse(node.func.value) == 'sensor'
    launch = (PACKAGE.parent / 'launch/demo_hud.launch.py').read_text()
    assert 'IncludeLaunchDescription' not in launch
    assert "executable='demo_hud'" in launch


def test_headless_layout_and_capture(config, data, tmp_path, monkeypatch):
    monkeypatch.setenv('SDL_VIDEODRIVER', 'dummy')
    from project_support.demo_hud_render import CaptureWriter, HudRenderer
    renderer = HudRenderer(config)
    writer = CaptureWriter(tmp_path)
    writer.start()
    try:
        snapshot = data.snapshot()
        for minimal, minimap, phase in [(False, True, 'ROAD'), (True, False, 'SIGNAL'),
                                        (False, True, 'PARKED'), (False, False, 'FAILED')]:
            renderer.minimal, renderer.minimap = minimal, minimap
            snapshot['phase'] = phase
            surface = renderer.render(snapshot)
            assert surface.get_size() == (1920, 1080)
        writer.capture(surface)
        writer.close()
        assert len(list(tmp_path.glob('screenshot_*.png'))) == 1
        renderer.enabled = False
        renderer.render(snapshot)
        assert renderer.canvas.get_at((600, 40))[:3] == (18, 25, 34)
    finally:
        writer.close()
        renderer.close()


def test_runtime_node_subscriptions_only_and_installed_launch(config, monkeypatch):
    pytest.importorskip('rclpy')
    from project_support.demo_hud import DemoHudNode
    from rclpy.node import Node
    import rclpy
    monkeypatch.setenv('ROS_DOMAIN_ID', '197')
    if not rclpy.ok():
        rclpy.init()

    def infrastructure_only(self, message, topic, *args, **kwargs):
        # Humble Node always creates its built-in parameter event publisher.
        assert topic == '/parameter_events'
        return Node.create_publisher(self, message, topic, *args, **kwargs)

    monkeypatch.setattr(DemoHudNode, 'create_publisher', infrastructure_only)
    monkeypatch.setattr(DemoHudNode, 'create_client', lambda *a,
                        **kw: pytest.fail('HUD service client'))
    node = DemoHudNode()
    try:
        assert {s.topic_name for s in node.subscriptions} == set(config['topics'].values())
        assert [p.topic_name for p in node.publishers] == ['/parameter_events']
    finally:
        node.destroy_node()
        rclpy.shutdown()


def test_fake_world_camera_switch_and_owned_cleanup(config, data):
    carla = pytest.importorskip('carla')
    sensors = []
    transform = carla.Transform(carla.Location(x=1, y=2, z=.3))
    ego = NS(id=10, type_id='vehicle.lincoln.mkz_2020', is_alive=True,
             attributes={'role_name': 'ego_vehicle'},
             bounding_box=carla.BoundingBox(carla.Location(), carla.Vector3D(2.4, .9, .8)),
             get_transform=lambda: transform, get_location=lambda: transform.location,
             get_control=lambda: NS(gear=1))

    def spawn(bp, relative, attach_to, **kwargs):
        assert attach_to is ego and isinstance(relative, carla.Transform)
        sensor = FakeSensor(len(sensors) + 20, bp.type_id)
        sensor.listen = lambda callback: None
        sensor.set_transform = lambda value: setattr(sensor, 'view_transform', value)
        sensors.append(sensor)
        return sensor

    def blueprint(name):
        assert name in ('sensor.camera.rgb', 'sensor.other.collision')
        return NS(type_id=name, set_attribute=lambda key, value: None,
                  has_attribute=lambda key: True)

    frame = [1]
    world = NS(id=1, get_snapshot=lambda: NS(frame=frame[0], find=lambda identity: ego),
               get_actors=lambda: NS(filter=lambda pattern: [ego]),
               get_blueprint_library=lambda: NS(find=blueprint), spawn_actor=spawn)
    api = NS(Client=lambda *args: NS(set_timeout=lambda timeout: None,
                                     get_world=lambda: world),
             Transform=carla.Transform, Location=carla.Location, Rotation=carla.Rotation,
             AttachmentType=carla.AttachmentType)
    worker = CarlaViewer(config, data, log=lambda msg: None, carla_api=api)
    try:
        for _ in range(2):
            with pytest.raises(RuntimeError, match='existing CARLA interface ticks'):
                worker.connect()
        assert sensors == []  # A nonzero but frozen snapshot must not spawn sensors.
        frame[0] += 1
        worker.connect()
        worker.observe({})
        assert data.snapshot()['gear'] == 'D'
        expired = NS(id=11, is_alive=True, get_transform=lambda: transform,
                     bounding_box=carla.BoundingBox())
        worker.vehicles.append(expired)
        with np.errstate(divide='raise', invalid='raise'):
            assert worker.observe({}) == []
        assert data.snapshot()['min_gap'] is None
        for expected, name in enumerate(('HIGH CHASE', 'SIDE', 'TOP', 'CHASE'), start=1):
            worker.next_view()
            assert worker.view == expected % 4
            assert worker.VIEWS[worker.view] == name
            worker.switch_view(worker.view)
            assert worker.active_view == expected % 4 and len(sensors) == 2
        assert all(s.destroyed == 0 for s in sensors)
        camera, worker.camera = worker.camera, ego
        with pytest.raises(RuntimeError, match='HUD-owned RGB'):
            worker.switch_view(0)
        worker.camera = camera
        worker.spawn_camera(1)
        assert sensors[0].destroyed == 1 and sensors[1].destroyed == 0
        assert len(worker.owned.sensors) == 2
    finally:
        worker.disconnect()
    assert all(s.destroyed == 1 for s in sensors)


def test_actor_box_ignores_removed_or_nonfinite_actors():
    def removed():
        raise RuntimeError('actor was removed')
    assert actor_box(NS(get_transform=removed)) is None
    transform = NS(rotation=NS(yaw=0), transform=lambda location: location)
    for hx, hy in [(0, 1), (1, 0), (math.nan, 1), (1, math.inf)]:
        box = NS(location=NS(x=0, y=0), rotation=NS(yaw=0), extent=NS(x=hx, y=hy))
        assert actor_box(NS(get_transform=lambda: transform, bounding_box=box)) is None


@pytest.mark.parametrize('mode,shutdown', [
    ('run', signal.SIGINT), ('direct', signal.SIGTERM), ('launch', signal.SIGINT),
])
def test_installed_entrypoints_and_signal_exit(config, tmp_path, mode, shutdown):
    pytest.importorskip('rclpy')
    from ament_index_python.packages import get_package_prefix
    config['camera']['port'] = 65534  # No contact with an existing driving world.
    config['world_overlay']['enabled'] = False
    config_file = tmp_path / 'hud.yaml'
    config_file.write_text(yaml.safe_dump(config))
    if mode == 'launch':
        command = ['ros2', 'launch', 'project_support', 'demo_hud.launch.py',
                   f'config_file:={config_file}']
    else:
        executable = Path(get_package_prefix('project_support')) / 'lib/project_support/demo_hud'
        command = (['ros2', 'run', 'project_support', 'demo_hud'] if mode == 'run'
                   else [str(executable)])
        command += ['--ros-args', '-p', f'config_file:={config_file}']
    env = dict(os.environ, SDL_VIDEODRIVER='dummy', ROS_DOMAIN_ID='197',
               ROS_LOG_DIR=str(tmp_path / 'ros_log'), PYTHONUNBUFFERED='1')
    output = tmp_path / 'output.txt'
    with output.open('w') as stream:
        process = subprocess.Popen(command, env=env, stdout=stream,
                                   stderr=subprocess.STDOUT, start_new_session=True)
        try:
            deadline = time.monotonic() + 15
            while 'Demo HUD:' not in output.read_text() and process.poll() is None:
                assert time.monotonic() < deadline, output.read_text()
                time.sleep(.05)
            assert process.poll() is None, output.read_text()
            os.killpg(process.pid, shutdown)
            assert process.wait(timeout=10) == 0, output.read_text()
            assert 'Traceback' not in output.read_text()
        finally:
            if process.poll() is None:
                os.killpg(process.pid, signal.SIGTERM)
                process.wait(timeout=10)
