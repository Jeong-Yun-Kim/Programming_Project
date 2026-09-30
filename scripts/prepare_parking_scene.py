#!/usr/bin/env python3
"""A: measured geometry without spawning; B: parked actors; cleanup retained scenes."""
import argparse
from datetime import datetime, timezone
import json
from pathlib import Path
import signal
import sys

import yaml

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT/'ros2_ws/src/project_support'))
from full_mission_parking import ParkingSurvey
from project_support.parking_scene import (MODEL, LotSurface, ParkingScene, select_layout,
    draw_layout, clean_scene, static_boxes, pose_box, snapshot_ready)
from project_support.hybrid_astar_parking import rectangle_clearance

DEFAULT = ROOT/'configs/generated/validation/candidate_0136_verified/realistic_parking_scene.yaml'


def main():
    import carla
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('stage', choices=('geometry', 'static', 'clean'))
    parser.add_argument('--scene-config', type=Path, default=DEFAULT)
    parser.add_argument('--keep-parking-scene', action='store_true')
    parser.add_argument('--host', default='127.0.0.1')
    parser.add_argument('--port', type=int, default=2000)
    args = parser.parse_args()
    folder = ROOT/'results/parking'/('scene_'+datetime.now(timezone.utc).strftime('%Y%m%dT%H%M%S_%fZ'))
    folder.mkdir(parents=True)
    report = dict(stage=args.stage, status='FAILED')
    scene = settings = world = None
    def interrupt(signum, frame):
        raise KeyboardInterrupt(f'signal {signum}')
    signal.signal(signal.SIGINT, interrupt)
    signal.signal(signal.SIGTERM, interrupt)
    try:
        client = carla.Client(args.host, args.port)
        client.set_timeout(20.)
        world = client.get_world()
        snapshot_ready(world, allow_bootstrap_tick=True)
        if args.stage == 'clean':
            report.update(status='SUCCESS', destroyed_actor_ids=clean_scene(world))
            return 0
        if world.get_map().name.rsplit('/', 1)[-1] != 'Town05':
            raise RuntimeError('The verified Town05 parking lot is required')
        if world.get_actors().filter('vehicle.*'):
            raise RuntimeError('A/B require an empty server: stop the Stock stack and scene-clean first')
        bp = world.get_blueprint_library().find(MODEL)
        if bp.id != MODEL:
            raise RuntimeError('Measured blueprint is unavailable')
        source = ROOT/'configs/generated/validation/candidate_0136_verified/validation.yaml'
        saved = yaml.safe_load(source.read_text())
        parking = saved['candidate']['parking']
        dimensions = saved['vehicle_probe']['dimensions_m']
        measured = yaml.safe_load(source.with_name('parking_mvp_validation.yaml').read_text())['vehicle']
        survey = ParkingSurvey(world, world.get_map(), carla, dimensions)
        if args.stage == 'geometry':
            print('Measuring connected parking-lot ground (no actors spawned)', flush=True)
            surface = LotSurface(survey, parking['goal_pose'])
            print('Connected lot cells:', len(surface.cells), flush=True)
            layout = select_layout(survey, parking, dimensions, measured['bbox_offset'], surface)
            document = dict(schema_version=1, map='Town05',
                source_validation=str(source.relative_to(ROOT)),
                blueprint_measurement_source='parking_mvp_validation.yaml vehicle / live MKZ actor bbox',
                parking_scene=layout)
            args.scene_config.parent.mkdir(parents=True, exist_ok=True)
            boundary_file = args.scene_config.with_suffix('.surface.json')
            boundary_file.write_text(json.dumps(surface.record(), indent=2)+'\n')
            document['lot_surface_file'] = boundary_file.name
            args.scene_config.write_text(yaml.safe_dump(document, sort_keys=False))
            report.update(status='SUCCESS', parking_scene=layout, ground_rays=survey.ray_count,
                          rejected_footprints=dict(survey.failures), spawned_actors=0)
        else:
            document = yaml.safe_load(args.scene_config.read_text())
            layout = document['parking_scene']
            settings = world.get_settings()
            temporary = world.get_settings()
            temporary.synchronous_mode, temporary.fixed_delta_seconds = True, .05
            world.apply_settings(temporary)
            scene = ParkingScene(world, carla, layout, world.tick)
            scene.spawn()
            # Rebuild the inventory after the actors exist, as in the planner.
            rebuilt = ParkingSurvey(world, world.get_map(), carla, dimensions)
            boxes = scene.boxes()
            static = [b for b in static_boxes(rebuilt)
                      if all(abs(b[0]-own[0])+abs(b[1]-own[1]) > .1 for own in boxes.values())]
            target = pose_box(layout['target']['pose'], layout['slot_dimensions_m'])
            minimum = min(rectangle_clearance(body, obstacle) for body in boxes.values() for obstacle in static)
            if minimum < .1 or any(rectangle_clearance(target, b) < .1 for b in boxes.values()):
                raise RuntimeError('Actual parked bbox violates static or empty target space')
            scene.verify_unchanged()
            report.update(status='SUCCESS', scene=scene.state, minimum_static_clearance_m=minimum,
                          target_empty=True, actors_in_rebuilt_survey=2)
        draw_layout(world, carla, layout)
        p = layout['target']['pose']
        world.get_spectator().set_transform(carla.Transform(carla.Location(p['x']+4, -p['y'], p['z']+24),
                                                           carla.Rotation(pitch=-90., yaw=90.)))
    except (Exception, KeyboardInterrupt) as error:
        report['error'] = f'{type(error).__name__}: {error}'
        print(report['error'], flush=True)
    finally:
        try:
            if scene:
                scene.close(keep=args.keep_parking_scene and report['status'] == 'SUCCESS')
        except Exception as error:
            report.update(status='FAILED', cleanup_error=str(error))
        finally:
            if settings:
                try:
                    world.apply_settings(settings)
                except Exception as error:
                    report.update(status='FAILED', settings_restore_error=str(error))
        (folder/'result.yaml').write_text(yaml.safe_dump(report, sort_keys=False))
        print('RESULT', folder/'result.yaml', report['status'], flush=True)
    return 0 if report['status'] == 'SUCCESS' else 2


if __name__ == '__main__':
    raise SystemExit(main())
