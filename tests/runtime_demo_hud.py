"""
Audit the real HUD against an already running CARLA/Autoware stack.

Starts no simulation or mission and publishes no commands. Only the production
HUD owns sensors. Records real frames, snapshots, timing and sensor cleanup.
"""

import argparse
import csv
import json
import os
from pathlib import Path
import signal
import sys
import time

import carla
import numpy as np
import pygame

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / 'ros2_ws/src/project_support'))
from project_support import demo_hud  # noqa: E402,I100
from project_support.demo_hud_render import CaptureWriter, HudRenderer  # noqa: E402,I100


def timing(samples):
    if len(samples) < 3:
        return {'samples': len(samples)}
    intervals = np.diff(samples)
    return {'samples': len(samples), 'hz': float(1 / np.mean(intervals)),
            'median_ms': float(np.median(intervals) * 1000),
            'p95_ms': float(np.percentile(intervals, 95) * 1000),
            'max_ms': float(np.max(intervals) * 1000)}


def inventory(world):
    return {str(a.id): {'type': a.type_id, 'role': a.attributes.get('role_name', '')}
            for a in world.get_actors()}


def settings(world):
    value = world.get_settings()
    return {key: getattr(value, key) for key in (
        'synchronous_mode', 'fixed_delta_seconds', 'no_rendering_mode',
        'substepping', 'max_substep_delta_time', 'max_substeps')}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('output', type=Path)
    parser.add_argument('--seconds', type=float, default=45.)
    parser.add_argument('--baseline-seconds', type=float, default=15.)
    parser.add_argument('--exercise-keys', action='store_true')
    parser.add_argument('--exit-on-parked', action='store_true')
    parser.add_argument('--headless', action='store_true')
    parser.add_argument('--config', type=Path, help='Existing HUD config to audit')
    parser.add_argument('--exit-via', choices=('esc', 'sigint', 'sigterm'), default='esc')
    args = parser.parse_args()
    if args.seconds <= 0 or args.baseline_seconds < 0:
        parser.error('Durations must be positive, baseline may be zero')
    if args.headless:
        os.environ['SDL_VIDEODRIVER'] = 'dummy'
    args.output.mkdir(parents=True, exist_ok=False)
    client = carla.Client('127.0.0.1', 2000)
    client.set_timeout(2.)
    world = client.get_world()
    deadline = time.monotonic() + 5
    while not world.get_snapshot().frame and time.monotonic() < deadline:
        time.sleep(.05)  # Await the existing owner's stream, never bootstrap a tick.
    before_settings, before_actors = settings(world), inventory(world)
    if not any(a['role'] == 'ego_vehicle' for a in before_actors.values()):
        raise RuntimeError('Start the existing CARLA/Autoware stack first')
    phase = ['before']
    ticks = {'before': [], 'hud': [], 'after': []}
    callback = world.on_tick(lambda snapshot: ticks[phase[0]].append(time.monotonic()))
    captures = CaptureWriter(args.output)
    captures.start()
    original_render, original_node = HudRenderer.render, demo_hud.DemoHudNode
    control_times = []
    report = {'settings_before': before_settings, 'actors_before': before_actors,
              'phases': [], 'key_events': [], 'sensor_ids': [], 'snapshots': 0}
    started = first_camera = parked_at = last_sample = None
    scheduled = []
    camera_frames, ui_fps = set(), []
    signals_seen = set()
    before_close = {}
    last_view, view_due = None, None
    report['views'] = []

    class AuditNode(original_node):

        def __init__(self):
            super().__init__()
            from autoware_control_msgs.msg import Control
            self.create_subscription(Control, '/control/command/control_cmd',
                                     lambda msg: control_times.append(time.monotonic()), 20)

    def render(renderer, data, frame=None, view='CHASE', overlay=True, fps=0.):
        nonlocal started, first_camera, parked_at, last_sample, before_close, last_view, view_due
        surface = original_render(renderer, data, frame, view, overlay, fps)
        now = time.monotonic()
        if started is None:
            started = now
        if frame:
            camera_frames.add(frame[1].frame)
            if view != last_view:
                last_view, view_due = view, now + .5
            if view_due is not None and now >= view_due:
                view_due = None
                cameras = [a for a in world.get_actors().filter('sensor.camera.rgb')
                           if a.attributes.get('role_name') == 'demo_hud_rgb']
                report['views'].append({'view': view, 'sensor_ids': [a.id for a in cameras]})
                captures.capture(surface, 'view_' + view.replace(' ', '_'))
            if first_camera is None:
                first_camera = now
                (args.output / 'camera_ready').write_text('Real RGB frame received\n')
                captures.capture(surface, 'camera_ready')
                print('REAL CAMERA READY', flush=True)
                if args.exercise_keys:
                    scheduled.extend((now + delay, key) for delay, key in [
                        (2, pygame.K_F1), (3, pygame.K_F1), (4, pygame.K_F2), (5, pygame.K_F2),
                        (6, pygame.K_F3), (8, pygame.K_F3), (10, pygame.K_F3), (12, pygame.K_F3),
                        (14, pygame.K_F4), (15, pygame.K_F4), (16, pygame.K_F5),
                        (17, pygame.K_F5), (18, pygame.K_F9),
                    ])
        while scheduled and now >= scheduled[0][0]:
            _, key = scheduled.pop(0)
            pygame.event.post(pygame.event.Event(pygame.KEYDOWN, key=key))
            report['key_events'].append(pygame.key.name(key))
        if data['phase'] not in report['phases']:
            report['phases'].append(data['phase'])
            captures.capture(surface, 'phase_' + data['phase'].replace(' ', '_'))
            (args.output / ('phase_' + data['phase'].replace(' ', '_') + '.json')).write_text(
                json.dumps(data, indent=2))
            print('PHASE', data['phase'], 'state', data['state'], flush=True)
        observed_signal = data.get('signal')
        if observed_signal:
            identity = (observed_signal['id'], observed_signal['color'])
            if identity not in signals_seen:
                signals_seen.add(identity)
                captures.capture(surface, 'signal_' + '_'.join(identity))
        if last_sample is None or now - last_sample >= .1:
            last_sample = now
            row = {key: data.get(key) for key in fields if key in data}
            row.update(wall_s=now - started, ui_fps=fps,
                       camera_frame=frame[1].frame if frame else '',
                       progress=data['progress']['ratio'] if data['progress'] else '',
                       signal_color=(data['signal'] or {}).get('color', ''),
                       objects=len(data['objects']) if data['objects'] is not None else '')
            for key in ('alpha', 'beta', 'solver_time_ms', 'segment_id'):
                row[key] = (data.get('adaptive') or {}).get(key, '')
            writer.writerow(row)
            stream.flush()
            report['snapshots'] += 1
            if now - started > 5:
                ui_fps.append(fps)
        if data['phase'] == 'PARKED' and parked_at is None:
            parked_at = now
            report['parked_snapshot'] = data
        done = ((args.exit_on_parked and parked_at and now - parked_at > 3)
                or now - started >= args.seconds or (args.output / 'stop').exists())
        if done and not before_close:
            before_close = inventory(world)
            report['actors_before_close'] = before_close
            report['sensor_ids'] = [key for key, actor in before_close.items()
                                    if actor['role'].startswith('demo_hud_')]
            captures.capture(surface, 'final')
            report['exit_via'] = args.exit_via
            report['observed_signals'] = sorted(signals_seen)
            if args.exit_via == 'esc':
                pygame.event.post(pygame.event.Event(pygame.KEYDOWN, key=pygame.K_ESCAPE))
            else:
                signal.raise_signal(signal.SIGINT if args.exit_via == 'sigint' else signal.SIGTERM)
        return surface

    fields = ['wall_s', 'ui_fps', 'camera_frame', 'phase', 'state', 'controller', 'speed',
              'target', 'cte', 'yaw_error', 'acceleration', 'jerk', 'gear', 'progress',
              'signal_color', 'lead_gap', 'min_gap', 'objects', 'parking_distance',
              'parking_yaw', 'collisions', 'stale', 'alpha', 'beta', 'solver_time_ms',
              'segment_id']
    try:
        print('BASELINE TIMING', args.baseline_seconds, flush=True)
        time.sleep(args.baseline_seconds)
        phase[0] = 'hud'
        HudRenderer.render, demo_hud.DemoHudNode = render, AuditNode
        with (args.output / 'telemetry.csv').open('x', newline='') as stream:
            writer = csv.DictWriter(stream, fieldnames=fields)
            writer.writeheader()
            hud_args = ['--ros-args', '-p', 'use_sim_time:=true']
            if args.config:
                hud_args += ['-p', 'config_file:=' + str(args.config.resolve())]
            demo_hud.main(args=hud_args)
        phase[0] = 'after'
        time.sleep(5)
        after_actors = inventory(world)
        report.update(settings_after=settings(world), actors_after=after_actors,
                      camera_frames=len(camera_frames),
                      ui_fps_median=float(np.median(ui_fps)) if ui_fps else None,
                      control_wall_timing=timing(control_times),
                      world_wall_timing={key: timing(value) for key, value in ticks.items()},
                      settings_unchanged=settings(world) == before_settings,
                      hud_sensors_remaining=[key for key, a in after_actors.items()
                                             if a['role'].startswith('demo_hud_')])
        expected = {key for key, a in before_close.items()
                    if not a['role'].startswith('demo_hud_')}
        report['unrelated_actors_missing_at_exit'] = sorted(expected - set(after_actors))
        report['preexisting_actors_missing'] = sorted(set(before_actors) - set(after_actors))
        report['owned_sensor_cleanup_passed'] = not report['hud_sensors_remaining']
        report['cleanup_passed'] = (not report['hud_sensors_remaining']
                                    and not report['unrelated_actors_missing_at_exit'])
    finally:
        world.remove_on_tick(callback)
        captures.close()
        HudRenderer.render, demo_hud.DemoHudNode = original_render, original_node
        (args.output / 'report.json').write_text(json.dumps(report, indent=2))
    summary = {key: value for key, value in report.items()
               if key not in ('actors_before', 'actors_after', 'actors_before_close',
                              'parked_snapshot')}
    print(json.dumps(summary, indent=2))
    return 0 if (report.get('cleanup_passed') and report.get('settings_unchanged')
                 and report.get('camera_frames', 0) > 0) else 1


if __name__ == '__main__':
    raise SystemExit(main())
