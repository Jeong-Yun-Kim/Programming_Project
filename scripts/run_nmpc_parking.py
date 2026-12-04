#!/usr/bin/env python3
"""Stopped parking-only stages with evidence-gated NMPC takeover."""

import argparse
from datetime import datetime, timezone
import json
import math
import os
from pathlib import Path
import subprocess
import sys
import time

import yaml

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / 'ros2_ws/src/project_support'))
from nmpc_parking_validation import (  # noqa: E402,I100
    analyze, require_prerequisite, STAGES, weight_request)


def prepare(folder):
    """Reuse the manager's stopped reset procedure; no control/tick ownership."""
    import carla
    from run_parking import RosOwner
    from std_srvs.srv import SetBool

    owner = RosOwner()
    try:
        client = carla.Client('127.0.0.1', 2000)
        client.set_timeout(3.0)
        world = client.get_world()
        world.wait_for_tick(3.0)
        if (
            world.get_map().name.rsplit('/', 1)[-1] != 'Town05'
            or not world.get_settings().synchronous_mode
        ):
            raise RuntimeError('Existing Town05 synchronous interface required')
        vehicles = list(world.get_actors().filter('vehicle.*'))
        if len(vehicles) != 1 or vehicles[0].attributes.get('role_name') != 'ego_vehicle':
            raise RuntimeError(
                'Expected only the existing ego; clean retained fixtures using their owner'
            )
        ego = vehicles[0]
        stable = None
        deadline = time.monotonic() + 10
        while time.monotonic() < deadline:
            owner.engage.publish(owner.Engage(engage=False))
            owner.spin()
            world.wait_for_tick(3.0)
            now = time.monotonic()
            stopped = (
                ego.get_velocity().length() < 0.05
                and not owner.gate
                and now - owner.gate_wall < 0.5
            )
            stable = (now if stable is None else stable) if stopped else None
            if stable is not None and now - stable >= 0.5:
                break
        else:
            raise RuntimeError('Stopped/disengaged parking reset precondition failed')
        if (
            owner.node.count_publishers('/project/nmpc/active/control_cmd') != 0
            or owner.node.count_publishers('/carla/parking/control') != 1
        ):
            raise RuntimeError('Another road or parking controller is publishing')
        fixture = yaml.safe_load(
            (ROOT / 'configs/parking/reverse_collision_map_20261011.yaml').read_text()
        )
        base = yaml.safe_load(
            (
                ROOT / 'configs/generated/validation/candidate_0136_verified/validation.yaml'
            ).read_text()
        )
        p = fixture['handoff_actual']
        z = base['candidate']['parking']['approach_pose']['z']
        before = ego.get_transform()
        ego.set_transform(
            carla.Transform(
                carla.Location(p[0], -p[1], z), carla.Rotation(yaw=-math.degrees(p[2]))
            )
        )
        ego.set_target_velocity(carla.Vector3D())
        ego.set_target_angular_velocity(carla.Vector3D())
        service = owner.node.create_client(SetBool, '/carla/steering_reset')
        if not service.wait_for_service(timeout_sec=3.0):
            raise RuntimeError('Missing existing steering reset service')
        future = service.call_async(SetBool.Request(data=True))
        deadline = time.monotonic() + 5.0
        while not future.done() and time.monotonic() < deadline:
            owner.engage.publish(owner.Engage(engage=False))
            owner.spin()
            time.sleep(0.01)
        if not future.done() or not future.result().success:
            raise RuntimeError('Stopped steering reset rejected')
        for _ in range(40):
            owner.engage.publish(owner.Engage(engage=False))
            owner.spin()
            world.wait_for_tick(3.0)
        if ego.get_velocity().length() >= 0.05:
            raise RuntimeError('Ego did not settle after stopped reset')
        (folder / 'preparation.json').write_text(
            json.dumps(
                {
                    'ego_id': ego.id,
                    'before': str(before),
                    'after': str(ego.get_transform()),
                    'source': 'configs/parking/reverse_collision_map_20261011.yaml:handoff_actual',
                    'speed': ego.get_velocity().length(),
                    'tick_owner': 'existing_interface',
                },
                indent=2,
            )
        )
    finally:
        owner.close()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--stage', required=True, choices=STAGES)
    parser.add_argument('--prerequisite', type=Path)
    args = parser.parse_args()
    # Standalone parking admission proves fixed actual weights only (optionally
    # with the adaptive shadow). Reject an environment adaptive request before
    # CARLA is imported, the ego is prepared or evidence is created.
    try:
        weight_mode, adaptive_shadow = weight_request(os.environ)
    except ValueError as error:
        parser.error(str(error))
    if weight_mode != 'fixed':
        parser.error('Standalone parking admission runs fixed actual weights; adaptive '
                     'parking is admitted only in the integrated Full Mission handoff')
    through = STAGES.index(args.stage) - 1
    if through >= 0:
        require_prerequisite(ROOT, through, args.prerequisite)
    folder = (
        ROOT
        / 'results/nmpc_parking'
        / args.stage
        / datetime.now(timezone.utc).strftime('%Y%m%dT%H%M%S_%fZ')
    )
    folder.mkdir(parents=True, exist_ok=False)
    print('PARKING NMPC EVIDENCE', folder, flush=True)
    report = {'stage': args.stage, 'status': 'FAILED', 'evidence_kind': 'live'}
    try:
        prepare(folder)
        command = [
            sys.executable,
            str(ROOT / 'scripts/run_parking.py'),
            'drive',
            '--scene-config',
            str(
                ROOT
                / 'configs/generated/validation/candidate_0136_verified'
                / 'realistic_parking_scene.yaml'
            ),
            '--maneuver-config',
            str(ROOT / 'configs/parking/reverse_candidate_0136.yaml'),
            '--parking-controller-mode',
            'nmpc_parking_shadow' if through < 0 else 'nmpc_parking_active',
            '--output-dir',
            str(folder / 'parking'),
        ]
        if through >= 0:
            command += [
                '--parking-active-through',
                str(through),
                '--parking-prerequisite',
                str(args.prerequisite),
            ]
        environment = dict(os.environ, NMPC_WEIGHT_MODE='fixed',
                           NMPC_ADAPTIVE_SHADOW='1' if adaptive_shadow else '0')
        with (folder / 'parking.log').open('x') as stream:
            child = subprocess.run(command, cwd=ROOT, env=environment, stdout=stream,
                                   stderr=subprocess.STDOUT)
        reports = list((folder / 'parking').glob('*/result.yaml'))
        if len(reports) != 1:
            raise RuntimeError('Expected one parking evidence directory')
        report = analyze(ROOT, reports[0].parent, args.stage)
        report['child_returncode'] = child.returncode
        report['prerequisite'] = str(args.prerequisite) if through >= 0 else None
        if child.returncode:
            report['status'] = 'FAILED'
    except Exception as error:
        report['error'] = type(error).__name__ + ': ' + str(error)
    (folder / 'validation.yaml').write_text(yaml.safe_dump(report, sort_keys=False))
    print(yaml.safe_dump(report, sort_keys=False), flush=True)
    return 0 if report['status'] == 'PASS' else 2


if __name__ == '__main__':
    raise SystemExit(main())
