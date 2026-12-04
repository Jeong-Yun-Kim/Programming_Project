#!/usr/bin/env python3
"""NPC-free main mission, reusing the verified signal/parking lifecycle."""
import argparse
from datetime import datetime, timezone
import fcntl
import hashlib
import math
import os
from pathlib import Path
import signal
import subprocess
import sys
import time

import yaml

ROOT = Path(__file__).resolve().parents[1]
FIXTURE = ROOT/'configs/generated/validation/candidate_0136_verified'
RESULTS = ROOT/'results/main_full_mission'
sys.path.insert(0, str(ROOT/'ros2_ws/src/project_support'))


def load_config(path):
    config = yaml.safe_load(path.read_text())
    if not isinstance(config, dict) or config.get('schema_version') != 1:
        raise ValueError('Expected main mission config schema_version: 1')
    if config.get('npc', {}).get('enabled') is not False:
        raise ValueError('Main mission requires npc.enabled: false')
    if config.get('traffic', {}).get('enabled') is not True:
        raise ValueError('Main mission requires traffic.enabled: true')
    road = config.get('road', {})
    maximum = road.get('max_velocity_mps')
    if (isinstance(maximum, bool) or not isinstance(maximum, (int, float))
            or not math.isfinite(maximum) or not 4.17 < maximum <= 40/3.6):
        raise ValueError('Main road max_velocity_mps must exceed 4.17 and be <=40 km/h')
    if road.get('carla_wall_step_s') != .05:
        raise ValueError('Main mission requires carla_wall_step_s: 0.05')
    maneuver = (ROOT/config['parking']['maneuver_config']).resolve()
    document = yaml.safe_load(maneuver.read_text())
    scene = (ROOT/document['scene_config']).resolve()
    if not scene.is_file():
        raise ValueError('Maneuver scene_config is missing')
    return config, maneuver, scene


def parse_args(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('stage', nargs='?', default='help', choices=('stack', 'mission', 'clean', 'help'))
    parser.add_argument('--config', type=Path, default=ROOT/'configs/full_mission_main.yaml')
    parser.add_argument('--keep-parking-scene', action='store_true')
    parser.add_argument('--rviz', choices=('true', 'false'), default='true')
    parser.add_argument('--controller-mode', choices=('stock', 'nmpc_shadow', 'nmpc_active'), default='stock')
    parser.add_argument('--validate-args', action='store_true', help=argparse.SUPPRESS)
    args = parser.parse_args(argv)
    if args.keep_parking_scene and args.stage != 'mission':
        parser.error('--keep-parking-scene is only valid with mission')
    if args.stage == 'help':
        parser.print_help()
    else:
        try:
            args.config_data, args.maneuver, args.scene = load_config(args.config)
        except (ValueError, KeyError, OSError, TypeError) as error:
            parser.error(str(error))
    return args


def new_output(stage):
    folder = RESULTS/(stage+'_'+datetime.now(timezone.utc).strftime('%Y%m%dT%H%M%S_%fZ'))
    folder.mkdir(parents=True, exist_ok=False)
    return folder


def save(folder, report):
    (folder/'result.yaml').write_text(yaml.safe_dump(report, sort_keys=False))


def connect():
    import carla
    from project_support.parking_scene import snapshot_ready
    client = carla.Client('127.0.0.1', 2000)
    client.set_timeout(5.)
    world = client.get_world()
    snapshot_ready(world)  # Wait only; never bootstrap/tick or change settings.
    return client, world


def inventory(world):
    from project_support.npc_scenario import actor_pose
    return [dict(id=a.id, model=a.type_id, role=a.attributes.get('role_name', ''),
                 speed_mps=a.get_velocity().length(), pose=actor_pose(a))
            for a in world.get_actors().filter('vehicle.*')]


def check_inventory(rows, *, require_ego=True, parking=False):
    egos = [r for r in rows if r['role'] == 'ego_vehicle']
    if len(egos) != int(require_ego):
        raise RuntimeError('Expected exactly one existing ego' if require_ego else 'Stack requires no existing ego')
    others = [r for r in rows if r['role'] != 'ego_vehicle']
    allowed = {'parking_static_left', 'parking_static_right'} if parking else set()
    if any(r['role'] not in allowed for r in others):
        raise RuntimeError('Main mission forbids NPC/unowned vehicles: '+str(others))
    if parking and (len(others) > 2 or len({r['role'] for r in others}) != len(others)):
        raise RuntimeError('Duplicate parked vehicles')
    return egos


def stack_signal_map(folder):
    """Pair the checkout's signal map with the installed Town05 point cloud."""
    maps = ROOT / 'configs/generated/traffic_signals/Town05'
    pcd = Path(os.environ.get('TOWN05_POINTCLOUD_MAP',
                              Path.home() / 'autoware_data/maps/Town05/pointcloud_map.pcd'))
    inputs = {'lanelet2_map.osm': maps / 'lanelet2_map.osm',
              'map_projector_info.yaml': maps / 'map_projector_info.yaml',
              'pointcloud_map.pcd': pcd.expanduser()}
    for item in inputs.values():
        if not item.is_file():
            raise FileNotFoundError(f'Missing Town05 map input: {item}')
    output = folder / 'Town05'
    output.mkdir()
    for name, src in inputs.items():
        (output / name).symlink_to(src.resolve())
    return output


def stack(args):
    from main_mission_planner import DEFAULT_INSTALL, verify_build
    folder = new_output('stack')
    report = dict(stage='stack', status='FAILED', config=args.config_data)
    save(folder, report)
    try:
        report['planner_overlay'] = verify_build(DEFAULT_INSTALL)
        map_path = stack_signal_map(folder)
        cloud = (map_path / 'pointcloud_map.pcd').resolve()
        digest = hashlib.sha256()
        with cloud.open('rb') as stream:
            for chunk in iter(lambda: stream.read(1024 * 1024), b''):
                digest.update(chunk)
        report['pointcloud_map'] = {'path': str(cloud), 'size_bytes': cloud.stat().st_size,
                                    'sha256': digest.hexdigest()}
        _, world = connect()
        report.update(world_id=world.id, before=inventory(world))
        check_inventory(report['before'], require_ego=False)
        # The reused stack preflight is the existing map/bootstrap owner.
        command = ['bash', str(ROOT/'scripts/run_full_mission_parking.sh'), 'stack',
                   'signal_map_path:='+str(map_path),
                   'carla_wall_step_s:='+str(args.config_data['road']['carla_wall_step_s']),
                   'publish_dummy_objects:=true', 'rviz:='+args.rviz,
                   'main_planner_overlay:='+str(DEFAULT_INSTALL.resolve())]
        if args.controller_mode == 'nmpc_active':
            command.append('nmpc_control_container:=true')
        report.update(status='STARTING', command=command)
        save(folder, report)
        print('STACK EVIDENCE', folder, flush=True)
        with (folder/'stack.log').open('w') as log:
            child = subprocess.Popen(command, cwd=ROOT, stdout=log, stderr=subprocess.STDOUT)
            report['pid'] = child.pid
            save(folder, report)
            try:
                report['returncode'] = child.wait()
            except KeyboardInterrupt:
                child.send_signal(signal.SIGINT)
                report['returncode'] = child.wait()
        report['status'] = 'EXITED'
    except Exception as error:
        report['error'] = str(error)
    finally:
        save(folder, report)
    return 0 if report['status'] == 'EXITED' else 2


def cleanup_retained(world):
    """Remove only pairs recorded by this main mission in this same live world."""
    removed = []
    for path in sorted(RESULTS.glob('mission_*/parking/*/result.yaml')):
        report = yaml.safe_load(path.read_text())
        if not report.get('scene_kept') or report.get('world_id') != world.id:
            continue
        for side, spec in report.get('parking_scene', {}).get('actors', {}).items():
            actor = world.get_actor(spec['id'])
            if actor is None:
                continue
            p = actor.get_transform().location
            if (actor.attributes.get('role_name') != 'parking_static_'+side
                    or actor.type_id != spec['model']
                    or math.hypot(p.x-spec['pose']['x'], -p.y-spec['pose']['y']) > .05
                    or actor.get_velocity().length() >= .05):
                raise RuntimeError('Recorded main scene identity/stationarity mismatch; actor retained')
            if not actor.destroy():
                raise RuntimeError('Cannot clean owned parked actor '+str(actor.id))
            removed.append(actor.id)
    return removed


def verify_removed(world, identifiers, timeout=3.):
    """Destroy acknowledgements precede the next streamed actor-cache snapshot."""
    deadline = time.monotonic()+timeout
    while True:
        remaining = set(identifiers) & {a.id for a in world.get_actors().filter('vehicle.*')}
        if not remaining:
            return
        if time.monotonic() >= deadline:
            raise RuntimeError('Owned actor removal not observable: '+str(sorted(remaining)))
        # Existing interface owns ticks. Wait for its next frame, never tick here.
        world.wait_for_tick(min(.5, max(.001, deadline-time.monotonic())))


def accept_reports(signal_report, parking, maneuver, maneuver_path):
    # Reuse the existing independent measured-motion and gear-evidence checker;
    # importing this function does not start an NPC validation node or fixture.
    from run_npc_validation import verify_reverse_parking
    if (signal_report.get('status') != 'TRAFFIC_SIGNAL_VERIFIED'
            or signal_report.get('restoration_errors') or signal_report.get('red_overshoot')
            or not signal_report.get('signal_2395_green_pass') or not signal_report.get('route_uuid')):
        raise RuntimeError('Existing signal acceptance/restoration failed')
    if (parking.get('PARKING_DRIVE') != 'SUCCESS' or parking.get('state') != 'PARKED'
            or parking.get('collision_count') != 0 or parking.get('cleanup_errors')
            or not parking.get('barriers_restored') or not parking.get('final_slot_valid')
            or parking.get('minimum_clearance_m', 0.) <= 0.
            or parking.get('directions') != [1, -1, 1, -1]
            or set(parking.get('parking_scene', {}).get('actors', {})) != {'left', 'right'}
            or not parking.get('handoff', {}).get('road_cleanup_complete')):
        raise RuntimeError('Existing reverse parking/handoff/cleanup acceptance failed')
    verify_reverse_parking(parking, maneuver, str(maneuver_path),
                           hashlib.sha256(maneuver_path.read_bytes()).hexdigest())


def mission(args):
    import rclpy
    from rclpy.signals import SignalHandlerOptions
    from main_mission_telemetry import MainTelemetry
    from main_mission_speed import SmootherOverride

    folder = new_output('mission')
    report = dict(stage='mission', status='RUNNING', config=args.config_data,
                  evidence_directory=str(folder), cleanup_errors=[])
    sources = [args.config.resolve(), args.maneuver, args.scene,
               *[ROOT/'scripts'/name for name in ('main_full_mission.py', 'main_mission_speed.py',
                  'main_mission_telemetry.py', 'main_mission_diagnostics.py', 'run_full_mission_main.sh', 'run_full_mission_parking.sh',
                  'run_full_mission_signal.sh', 'run_parking.py')]]
    report['source_sha256'] = {str(p): hashlib.sha256(p.read_bytes()).hexdigest() for p in sources}
    (folder/'config.yaml').write_text(yaml.safe_dump(args.config_data))
    (folder/'source').mkdir()
    for p in sources:
        (folder/'source'/p.name).write_bytes(p.read_bytes())
    save(folder, report)
    print('MAIN EVIDENCE', folder, flush=True)
    child = monitor = override = log = world = None
    old_handlers = {s: signal.signal(s, lambda *_: (_ for _ in ()).throw(KeyboardInterrupt()))
                    for s in (signal.SIGINT, signal.SIGTERM)}
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    try:
        client, world = connect()
        report.update(world_id=world.id, server_version=client.get_server_version(),
                      fixed_delta_seconds=world.get_settings().fixed_delta_seconds)
        if world.get_map().name.rsplit('/', 1)[-1] != 'Town05':
            raise RuntimeError('Main mission requires Town05')
        if not world.get_settings().synchronous_mode or abs(report['fixed_delta_seconds']-.05) > 1e-9:
            raise RuntimeError('Existing interface must own synchronous physics dt 0.05')
        report['before_inventory'] = inventory(world)
        ego_id = check_inventory(report['before_inventory'])[0]['id']
        ego = world.get_actor(ego_id)
        if ego.get_velocity().length() >= .05:
            raise RuntimeError('Ego must be stopped before speed configuration')
        monitor = MainTelemetry(world, ego, folder, args.config_data)
        monitor.spin(2.)
        monitor.preflight()
        if args.controller_mode == 'nmpc_active':
            owners = [p.node_name for p in monitor.get_publishers_info_by_topic('/trajectory_follower/control_cmd')]
            proposals = [p.node_name for p in monitor.get_publishers_info_by_topic('/project/nmpc/active/control_cmd')]
            if owners != ['nmpc_road_gate'] or proposals != ['nmpc_road_controller']:
                raise RuntimeError('nmpc_active requires the prepared single NMPC road owner')
        report['controller_mode'] = args.controller_mode
        report['wall_step_s'] = monitor.wall_step
        override = SmootherOverride(monitor, folder, monitor.spin)
        report['speed_override'] = override.report
        monitor.smoother_status = override.report
        override.apply(float(args.config_data['road']['max_velocity_mps']))
        save(folder, report)
        env = dict(os.environ, PARKING_MISSION_LOG_DIR=str(folder/'mission'),
                   FULL_MISSION_SIGNAL_RESULTS_DIR=str(folder/'signal'))
        command = ['bash', str(ROOT/'scripts/run_full_mission_parking.sh'), 'mission',
                   '--scene-config', str(args.scene), '--maneuver-config', str(args.maneuver),
                   '--output-dir', str(folder/'parking')]
        if args.keep_parking_scene:
            command.append('--keep-parking-scene')
        if args.controller_mode != 'stock':
            command.append('controller:=' + args.controller_mode)
        if args.controller_mode == 'nmpc_active':
            command.append('goal_speed_tolerance_mps:=0.05')
            command.append('goal_brake_hold:=true')
        report['command'] = command
        log = (folder/'coordinator.log').open('w')
        child = subprocess.Popen(command, cwd=ROOT, env=env, start_new_session=True,
                                 stdout=log, stderr=subprocess.STDOUT)
        deadline = time.monotonic()+900.
        while child.poll() is None:
            monitor.spin(.05)
            monitor.sample()
            if time.monotonic() > deadline:
                raise RuntimeError('Main mission wall watchdog expired')
        if child.returncode:
            raise RuntimeError('Signal/parking mission failed: '+str(child.returncode))
        signals = list((folder/'signal').glob('*/traffic_signal_validation.yaml'))
        parking = list((folder/'parking').glob('*/result.yaml'))
        if len(signals) != 1 or len(parking) != 1:
            raise RuntimeError('Expected one current signal and parking report')
        report['signal'] = yaml.safe_load(signals[0].read_text())
        report['parking'] = yaml.safe_load(parking[0].read_text())
        accept_reports(report['signal'], report['parking'],
                       yaml.safe_load(args.maneuver.read_text()), args.maneuver)
        report['status'] = 'BEHAVIOR_VERIFIED'
    except (Exception, KeyboardInterrupt) as error:
        report['status'] = 'FAILED'
        report['error'] = f'{type(error).__name__}: {error}'
        if monitor and monitor.trajectory_stale_diagnostics:
            report['trajectory_stale_diagnostics'] = monitor.trajectory_stale_diagnostics
        print(report['error'], flush=True)
    finally:
        # Keep ROS and the sole interface alive for child braking/restoration.
        for s in old_handlers:
            signal.signal(s, signal.SIG_IGN)
        if child and child.poll() is None:
            child.send_signal(signal.SIGINT)
            try:
                child.wait(timeout=90.)
            except subprocess.TimeoutExpired:
                report['cleanup_errors'].append('Child cleanup timeout; component retained until stopped')
        if monitor:
            try:
                if report['status'] == 'FAILED':
                    monitor.disengage()
                monitor.wait_stopped()
                if child and child.poll() is None:
                    raise RuntimeError('Child still active; refusing component reload during pending cleanup')
                if override:
                    override.restore()
            except Exception as error:
                report['cleanup_errors'].append(str(error))
            report['telemetry'] = monitor.summary(report.get('signal', {}))
            report['collisions'] = monitor.collisions
            try:
                monitor.close()
            except Exception as error:
                report['cleanup_errors'].append(str(error))
            monitor.destroy_node()
        if world:
            try:
                report['after_inventory'] = inventory(world)
                check_inventory(report['after_inventory'], parking=args.keep_parking_scene)
            except Exception as error:
                report['cleanup_errors'].append(str(error))
        if log:
            log.close()
        if rclpy.ok():
            rclpy.shutdown()
        for s, handler in old_handlers.items():
            signal.signal(s, handler)
        telemetry = report.get('telemetry', {})
        if report['status'] == 'BEHAVIOR_VERIFIED':
            if ((telemetry.get('max_actual_speed_mps') or 0.) <= 8.
                    or (telemetry.get('max_target_speed_mps') or 0.) <= 4.67):
                report['status'] = 'SPEED_LIMITATION'
            elif telemetry.get('reference_errors') or not telemetry.get('reference_samples'):
                report['status'] = 'REFERENCE_FAILED'
            elif telemetry['max_target_speed_mps'] > args.config_data['road']['max_velocity_mps']+.01:
                report['status'] = 'CEILING_FAILED'
            else:
                report['status'] = 'SUCCESS'
        if report['cleanup_errors'] or report.get('collisions'):
            report['status'] = 'FAILED'
        save(folder, report)
        print('RESULT', folder/'result.yaml', report['status'], flush=True)
    return 0 if report['status'] == 'SUCCESS' else 2


def main(argv=None):
    args = parse_args(argv)
    if args.stage == 'help':
        return 0
    if args.validate_args:
        print(args.stage)
        return 0
    RESULTS.mkdir(parents=True, exist_ok=True)
    # Separate lock for stack; mission and clean must never overlap.
    with (RESULTS/('stack.lock' if args.stage == 'stack' else 'mission.lock')).open('w') as lock:
        try:
            fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
        except BlockingIOError:
            raise RuntimeError('Another main '+args.stage+' operation is active')
        if args.stage == 'stack':
            return stack(args)
        if args.stage == 'mission':
            return mission(args)
        folder = new_output('clean')
        report = dict(stage='clean', status='FAILED')
        try:
            _, world = connect()
            report.update(world_id=world.id, before_inventory=inventory(world))
            report['removed_actor_ids'] = cleanup_retained(world)
            verify_removed(world, report['removed_actor_ids'])
            report['after_inventory'] = inventory(world)
            report['removal_verified'] = True
            report['status'] = 'SUCCESS'
        except Exception as error:
            report['error'] = str(error)
        save(folder, report)
        print('RESULT', folder/'result.yaml', report['status'])
        return 0 if report['status'] == 'SUCCESS' else 2


if __name__ == '__main__':
    raise SystemExit(main())
