#!/usr/bin/env python3
"""Staged Main mission NMPC road takeover with independent gate fail-stop."""
import argparse
import hashlib
import json
import os
from pathlib import Path
import signal
import subprocess
import sys
import threading
import time

import yaml

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / 'ros2_ws/src/project_support'))


ADAPTIVE_DRIVING_STAGES = ('C', 'D', 'E', 'FULL')


def evidence_scope(stage, weight_mode):
    """
    Return the source scope a stage run executes and records.

    Fixed road launcher stages A-E bind to the road scope. FULL (parking,
    analysis, observer) and every adaptive driving stage (which executes the
    full-scope adaptive admission below) bind to the full scope.
    """
    adaptive = weight_mode == 'adaptive' and stage in ADAPTIVE_DRIVING_STAGES
    return 'full' if stage == 'FULL' or adaptive else 'road'


def adaptive_admission(full_identity):
    """
    Require the wrapper's current shadow Full Mission PASS before adaptive drive.

    Adaptive weights may drive only with the same current full-scope
    fixed-actual/adaptive-shadow Full Mission PASS that the context wrapper
    requires, so a direct call cannot bypass it. Fixed stages and the fixed
    --adaptive-shadow run that produces that proof never call this.
    """
    from run_context_adaptive_nmpc import require_shadow_proof

    return require_shadow_proof(
        Path(os.environ.get('NMPC_CONTEXT_RESULTS', ROOT / 'results/context_adaptive_nmpc')),
        full_identity)


def road_predecessor(root, previous, calibration, road_identity):
    """Newest live PASS of stage ``previous`` with the current calibration and road scope."""
    for path in sorted((root / 'results/nmpc_active' / previous).glob('*/validation.yaml'),
                       reverse=True):
        try:
            proof = yaml.safe_load(path.read_text())
        except (OSError, yaml.YAMLError):
            continue
        if (isinstance(proof, dict) and proof.get('status') == 'PASS'
                and proof.get('evidence_kind') == 'live' and proof.get('stage') == previous
                and proof.get('actuator_config_sha256') == calibration
                and proof.get('source_identity') == road_identity):
            return path
    return None


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--stage', required=True, choices=('A', 'B', 'C', 'D', 'E', 'FULL'))
    parser.add_argument('--weight-mode', choices=('fixed', 'adaptive'), default='fixed')
    parser.add_argument('--adaptive-shadow', action='store_true')
    args = parser.parse_args()
    if args.adaptive_shadow and args.weight_mode != 'fixed':
        parser.error('--adaptive-shadow requires --weight-mode fixed')
    os.environ['NMPC_WEIGHT_MODE'] = args.weight_mode
    os.environ['NMPC_ADAPTIVE_SHADOW'] = '1' if args.adaptive_shadow else '0'
    calibration = hashlib.sha256((ROOT/'configs/nmpc_actuator.yaml').read_bytes()
                                 + (ROOT/'configs/nmpc_steering_map.csv').read_bytes()).hexdigest()
    from nmpc_source_identity import source_identity
    scope = evidence_scope(args.stage, args.weight_mode)
    identity = source_identity(ROOT, scope)
    shadow_proof = None
    if scope == 'full' and args.weight_mode == 'adaptive':
        try:
            shadow_proof = adaptive_admission(source_identity(ROOT, 'full'))
        except RuntimeError as error:
            parser.error(str(error))
    previous = {'B': 'A', 'C': 'B', 'D': 'C', 'E': 'D', 'FULL': 'E'}.get(args.stage)
    predecessor = None
    if previous:
        predecessor = road_predecessor(ROOT, previous, calibration, source_identity(ROOT, 'road'))
        if predecessor is None:
            parser.error('Previous stage ' + previous
                         + ' has no current-source live PASS evidence')
    import carla
    import rclpy
    from rclpy.signals import SignalHandlerOptions
    from rclpy.executors import SingleThreadedExecutor
    from project_support.nmpc.evidence import new_directory
    from project_support.nmpc.ownership import RoadOwnership
    from project_support.nmpc_active_node import NMPCActiveNode
    from project_support.npc_scenario import ReferenceProjection, actor_pose, pose_at
    from project_support.traffic_signal_mapping import project
    from project_support.carla_traffic_light_bridge import discover

    directory = new_directory(ROOT / 'results/nmpc_active' / args.stage)
    print('ACTIVE EVIDENCE ' + str(directory), flush=True)
    report = dict(stage=args.stage, status='RUNNING', evidence_kind='live',
                  source_identity=identity, source_scope=scope,
                  predecessor=str(predecessor) if predecessor else None,
                  adaptive_shadow_proof=str(shadow_proof) if shadow_proof else None,
                  cleanup_errors=[], actuator_config_sha256=calibration)
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = NMPCActiveNode(
        ROOT, directory, mode='nmpc_shadow' if args.stage == 'A' else 'nmpc_active',
        weight_mode=args.weight_mode, adaptive_shadow=args.adaptive_shadow)
    executor = SingleThreadedExecutor()
    executor.add_node(node)
    ros_thread = threading.Thread(target=executor.spin, name='nmpc_ros', daemon=True)
    ros_thread.start()
    child = sensor = ownership = actuator = None
    stopped = False
    def interrupt(*_):
        nonlocal stopped
        stopped = True
    for sig in (signal.SIGINT, signal.SIGTERM):
        signal.signal(sig, interrupt)
    def spin(seconds):
        # CARLA RPC and staged supervision must never delay ROS /clock, input
        # callbacks or the serialized 10 Hz timer. Only this executor spins ROS.
        time.sleep(seconds)
    def save():
        (directory / 'validation.yaml').write_text(yaml.safe_dump(report, sort_keys=False))
    def stationary():
        s = node.inputs.get('state')
        return s and time.monotonic() - s['receipt'] < .5 and abs(s['value'][3]) < .05
    try:
        client = carla.Client('127.0.0.1', 2000)
        client.set_timeout(3.)
        world = client.get_world()
        from project_support.parking_scene import snapshot_ready
        snapshot_ready(world)
        egos = [a for a in world.get_actors().filter('vehicle.*') if a.attributes.get('role_name') == 'ego_vehicle']
        if len(egos) != 1:
            raise RuntimeError('Exactly one existing ego required')
        ego = egos[0]
        spin(2.)
        if not stationary() or node.engaged:
            raise RuntimeError('Start requires stopped/disengaged ego')
        if args.stage == 'A':
            # Real ROS message dry run uses current Stock final command and the
            # same solver/adapter on a deterministic stationary map reference.
            from project_support.nmpc.road_control import command_from_solution, populate_control
            from project_support.nmpc.reference import reference_horizon
            from project_support.reference_trajectory import ReferencePoint, ReferenceTrajectory
            from autoware_control_msgs.msg import Control
            from rosidl_runtime_py.convert import message_to_ordereddict
            state = node.inputs['state']['value'].copy()
            state[3] = 0.
            points = tuple(ReferencePoint(x=float(state[0]),
                y=float(state[1]), yaw=float(state[2]), v_ref=0.,
                curvature=0., t=i*.1, direction=1, segment_id=0, is_stop=True)
                for i in range(21))
            reference = ReferenceTrajectory('stationary_dry_run', 'stationary_synthetic', 'map', points)
            horizon = reference_horizon(reference, reference.project(state[0], state[1], frame_id='map'), node.config)
            result = node.solver.solve(state, horizon, (0., 0.))
            command = command_from_solution(result, node.config, (0., 0.), solved_at=1., now=1.,
                solution_trajectory_id=horizon.trajectory_id, trajectory_id=horizon.trajectory_id,
                reference_velocity=float(horizon.states[1, 3]))
            msg = populate_control(Control(), command, node.get_clock().now().to_msg())
            bounds_ok = abs(command.acceleration) < .01 and abs(command.steering) < .001
            report.update(status='PASS' if bounds_ok else 'FAILED', command=json.loads(json.dumps(message_to_ordereddict(msg))),
                          actual_publications=0, stock_final=node.inputs['applied']['value'],
                          bounds_ok=bounds_ok)
        else:
            ownership = RoadOwnership(node, directory, spin)
            ownership.prepare()
            node.acquire(ownership)
            spin(1.)
            if not node.graph_ok():
                raise RuntimeError('Prepared graph mismatch')
            ownership.event('VERIFIED_SINGLE_OWNER', endpoints=ownership.endpoints())
            # Explicit stationary setup, never an engaged driving fallback.
            # Clear retained parking/Stock steering at the gate while it still
            # overrides longitudinal commands with its disengaged stop hold.
            from autoware_control_msgs.msg import Control
            from project_support.nmpc.road_control import RoadCommand, populate_control
            from std_srvs.srv import SetBool, Trigger
            from autoware_vehicle_msgs.msg import Engage
            ownership.clear_stop()
            if node.count_publishers('/autoware/engage'):
                raise RuntimeError('Another lifecycle owner is active during stationary setup')
            disengage = node.create_publisher(Engage, '/autoware/engage', 1)
            setup_count = 0
            try:
                # Reuse the interface's existing stopped steering reset. This
                # setup-only false engage publisher is destroyed before Main.
                for _ in range(3):
                    disengage.publish(Engage(engage=False))
                    spin(.1)
                reply = ownership.call(SetBool, '/carla/steering_reset', SetBool.Request(data=True))
                if not reply.success:
                    raise RuntimeError(reply.message)
                for _ in range(50):
                    ownership.stopped()
                    disengage.publish(Engage(engage=False))
                    stamp = node.get_clock().now().to_msg()
                    msg = populate_control(Control(), RoadCommand(0., 0., 0., 0., 0., 0.), stamp)
                    msg.longitudinal.is_defined_jerk = False
                    msg.lateral.is_defined_steering_tire_rotation_rate = False
                    node.command_pub.publish(msg)
                    setup_count += 1
                    spin(.1)
                    if setup_count >= 10 and abs(node.inputs['applied']['value'][1]) < .01:
                        break
            finally:
                ownership.call(SetBool, '/carla/steering_reset', SetBool.Request(data=False))
                node.destroy_publisher(disengage)
            final = node.inputs['applied']['value']
            if not stationary() or final[0] > -1. or abs(final[1]) > .01:
                raise RuntimeError('Stationary alignment failed: ' + str(dict(applied=final,
                    state=node.inputs['state']['value'].tolist(), owner=node.owner_status)))
            ownership.event('STATIONARY_ALIGNMENT', publications=setup_count, applied=final)
            ownership.call(Trigger, '/vehicle_cmd_gate/service/external_emergency_stop', Trigger.Request())
            spin(.2)
            from project_support.nmpc.actuator import SteeringConverter
            actuator = SteeringConverter(ownership, ROOT)
            actuator.apply()
            if args.stage == 'B':
                before = ego.get_location()
                ownership.clear_stop()
                spin(.3)
                # Silence the heartbeat while this process and the solver remain
                # alive. Independent gate must brake without a driving command.
                relay_pid = node.owner_status.get('pid')
                if not relay_pid:
                    raise RuntimeError('Independent router PID unavailable for stationary fault injection')
                os.kill(relay_pid, signal.SIGSTOP)
                try:
                    spin(.8)
                finally:
                    os.kill(relay_pid, signal.SIGCONT)
                applied = node.inputs['applied']
                after = ego.get_location()
                ok = stationary() and applied['value'][0] <= -2.3 and before.distance(after) < .05
                report.update(status='PASS' if ok else 'FAILED', watchdog_acceleration=applied['value'][0],
                              displacement_m=before.distance(after), stationary_publications=setup_count,
                              actual_driving_publications=0)
            else:
                fixture = yaml.safe_load((ROOT / 'configs/generated/validation/candidate_0136_verified/validation.yaml').read_text())['candidate']
                path = fixture['reference_path']
                projection = ReferenceProjection(path)
                mapping = yaml.safe_load((ROOT / 'configs/generated/traffic_signals/traffic_signal_mapping.yaml').read_text())
                lights = discover(world, mapping)
                stop_s = {s['opendrive_id']: project(s['carla_stop_pose'], path)['s_m'] for s in mapping['signals']}
                report['stop_line_s'] = stop_s
                collisions = []
                sensor = world.spawn_actor(world.get_blueprint_library().find('sensor.other.collision'),
                                          carla.Transform(), attach_to=ego)
                sensor.listen(lambda e: collisions.append(dict(frame=e.frame, other_id=e.other_actor.id)))
                initial_missions = set((ROOT / 'results/main_full_mission').glob('mission_*'))
                log = (directory / 'main.log').open('w')
                child = subprocess.Popen(['bash', 'scripts/run_full_mission_main.sh', 'mission',
                    '--controller-mode', 'nmpc_active'], cwd=ROOT, start_new_session=True,
                    stdout=log, stderr=subprocess.STDOUT)
                deadline = time.monotonic() + 900
                stop_since = None
                crossed_signals = {key: False for key in stop_s}
                report['signal_crossings'] = {}
                while child.poll() is None:
                    spin(.025)
                    if stopped or time.monotonic() > deadline:
                        node.stop('INTERRUPTED_OR_WATCHDOG')
                    if node.started and not node.released:
                        pose = actor_pose(ego)
                        hit = project(pose, path)
                        front = ego.bounding_box.get_world_vertices(ego.get_transform())
                        front_s = float(max(projection.distances([[v.x, -v.y] for v in front])))
                        # Footprint containment, including yaw, using the same
                        # surveyed centerline. Extend endpoint tangents so the
                        # rear bumper at START is not mistaken for lane departure.
                        corners = []
                        import math
                        for vertex in front:
                            corner = dict(x=vertex.x, y=-vertex.y)
                            c = project(corner, path)
                            anchor = pose_at(path, c['s_m'])
                            corners.append(abs(-math.sin(c['yaw']) * (corner['x']-anchor['x'])
                                               + math.cos(c['yaw']) * (corner['y']-anchor['y'])))
                        corner_offset = max(corners)
                        remaining = stop_s['2413'] - front_s
                        colors = {key: str(light.get_state()) for key, light in lights.items()}
                        node.safety = dict(route_s=hit['s_m'], route_cte=hit['error_m'],
                            max_corner_offset=corner_offset,
                            signal_phase=colors['2413'], distance_to_stop_line=remaining)
                        if collisions:
                            node.stop('COLLISION')
                        if abs(hit['error_m']) > .6:
                            node.stop('SURVEYED_ROUTE_CORRIDOR')
                        if corner_offset > 1.70:
                            node.stop('VEHICLE_FOOTPRINT_CORRIDOR')
                        from project_support.nmpc.road_control import observe_signal_crossing
                        for key in stop_s:
                            was_crossed = crossed_signals[key]
                            try:
                                crossed_signals[key] = observe_signal_crossing(
                                    was_crossed, stop_s[key] - front_s, colors[key])
                            except ValueError as error:
                                node.stop(key + ': ' + str(error))
                            if crossed_signals[key] and not was_crossed:
                                report['signal_crossings'][key] = dict(
                                    color=colors[key], sim_time=node.get_clock().now().nanoseconds*1e-9,
                                    wall_time=time.time(), front_s=front_s)
                        cutoff = {'C': 20., 'D': 85., 'E': 90.}.get(args.stage)
                        if cutoff is not None and hit['s_m'] >= cutoff:
                            node.stop('STAGE_' + args.stage + '_BOUNDARY', planned=True)
                    if node.failure or node.planned_stop:
                        if stationary():
                            stop_since = stop_since or time.monotonic()
                            if time.monotonic() - stop_since > 1:
                                child.send_signal(signal.SIGINT)
                                break
                        else:
                            stop_since = None
                if child.poll() is None:
                    end = time.monotonic() + 90
                    while child.poll() is None and time.monotonic() < end:
                        spin(.05)
                    if child.poll() is None:
                        raise RuntimeError('Main cleanup timeout; ownership retained')
                log.close()
                missions = set((ROOT / 'results/main_full_mission').glob('mission_*')) - initial_missions
                report.update(main_directories=[str(p) for p in missions], main_returncode=child.returncode,
                              collisions=collisions, safe_stop=bool(stationary()))
                main_reports = [yaml.safe_load((p / 'result.yaml').read_text()) for p in missions]
                full_ok = len(main_reports) == 1 and main_reports[0]['status'] == 'SUCCESS'
                stage_ok = bool(node.planned_stop) and stationary() and not collisions
                report['status'] = 'PASS' if not node.failure and (full_ok if args.stage == 'FULL' else stage_ok) else 'FAILED'
    except Exception as exc:
        report.update(status='FAILED', error=type(exc).__name__ + ': ' + str(exc))
        print(report['error'], flush=True)
        if node.acquired:
            node.stop(report['error'])
    finally:
        if child and child.poll() is None:
            child.send_signal(signal.SIGINT)
            until = time.monotonic() + 90
            while child.poll() is None and time.monotonic() < until:
                spin(.05)
        if ownership:
            try:
                node.release('RUN_FINISHED')
                until = time.monotonic() + 20
                while (not stationary() or node.engaged) and time.monotonic() < until:
                    spin(.05)
                if actuator:
                    actuator.restore()
                ownership.restore()
            except Exception as exc:
                report['cleanup_errors'].append(str(exc))
                report['status'] = 'FAILED'
        if sensor:
            sensor.stop()
            if not sensor.destroy():
                report['cleanup_errors'].append('Owned collision sensor cleanup failed')
        executor.shutdown(timeout_sec=5.)
        ros_thread.join(timeout=5.)
        report['nmpc'] = node.close_evidence()
        if report['nmpc']['failure']:
            report['status'] = 'FAILED'
        node.destroy_node()
        rclpy.shutdown()
        try:
            if source_identity(ROOT, scope) != identity:
                report['status'] = 'FAILED'
                report['source_identity_error'] = 'Scoped sources changed during the run'
        except RuntimeError as exc:
            report['status'] = 'FAILED'
            report['source_identity_error'] = str(exc)
        save()
        print(yaml.safe_dump({k:v for k,v in report.items() if k != 'nmpc'}, sort_keys=False), flush=True)
    return 0 if report['status'] == 'PASS' else 2


if __name__ == '__main__':
    raise SystemExit(main())
