#!/usr/bin/env python3
"""Read completed mission evidence into editing cues; never changes source evidence."""

import argparse
import csv
import json
from pathlib import Path

import yaml


def rows(path):
    """Read CSV without modifying its contents."""
    with path.open() as stream:
        return list(csv.DictReader(stream))


def extract(source):
    """Extract observed cues, preserving the two simulation clock domains."""
    summary_path = source / 'summary.yaml'
    summary = yaml.safe_load(summary_path.read_text()) if summary_path.exists() else {}
    adaptive = (source / 'context.csv').exists() and 'main' in summary
    main = Path(summary['main']) if adaptive else source
    road = rows(main / 'road_telemetry.csv')
    road = [r for r in road if r['engaged'] == 'True']
    if not road:
        raise ValueError('No engaged road samples')
    origin = float(road[0]['simulation_time'])
    offset = float(road[0]['carla_elapsed_seconds']) - origin
    parks = list((main / 'parking').glob('*/result.yaml'))
    if len(parks) != 1:
        raise ValueError('Expected one parking result')
    park = yaml.safe_load(parks[0].read_text())
    telemetry = rows(parks[0].parent / 'telemetry.csv')
    observer = []
    if adaptive:
        observer = [json.loads(line) for line in
                    (source / 'handoff_events.jsonl').read_text().splitlines()]
        observer = [e for e in observer if e['kind'] == 'odometry']
    events = {}

    def add(name, stamp, basis):
        if stamp is None:
            events[name] = {'status': 'unavailable', 'basis': basis}
            return
        seconds = stamp - origin
        near = min(observer, key=lambda e: abs(e['sim'] - stamp)) if observer else None
        events[name] = {'ros_sim_s': stamp, 'mission_sim_s': round(seconds, 3),
                        'sim_cue': f'{int(seconds)//60:02}:{seconds%60:05.2f}', 'basis': basis}
        if near and abs(near['sim'] - stamp) <= .2:
            events[name]['wall_epoch_s'] = near['epoch']
            events[name]['wall_alignment_error_s'] = abs(near['sim'] - stamp)

    def first(predicate):
        return next((float(r['simulation_time']) for r in road if predicate(r)), None)

    add('START', origin, 'first engaged road telemetry sample')
    add('CURVE', first(lambda r: 46 <= float(r['route_s_m']) <= 85.704),
        'first sample in documented first curve s=46..85.704m')
    add('2413_STOP', first(lambda r: r['signal_2413'].lower() == 'red' and
        0 <= float(r['distance_to_2413_stop_line_m']) <= 3 and
        abs(float(r['ego_speed_mps'])) <= .05), 'observed stop cue; not safety acceptance')
    add('2413_GREEN', first(lambda r: r['signal_2413'].lower() == 'green'),
        'first engaged GREEN observation')
    add('2395_PASS', first(lambda r: r['signal_2395'].lower() == 'green' and
        float(r['distance_to_2395_stop_line_m']) <= 0), 'first front-bumper crossing sample')
    acquired = park.get('parking_acquisition', {}).get('wall_time')
    acquisition_state = (min(observer, key=lambda e: abs(e['epoch'] - acquired))
                         if acquired and observer else None)
    add('PARKING_HANDOFF', acquisition_state['sim'] if acquisition_state else
        float(telemetry[0]['time_s']) - offset,
        'observer aligned to parking acquisition' if acquisition_state else
        'first parking telemetry sample; setup may precede motion')
    for i in range(3):
        changes = park.get('GEAR_CHANGES', [])
        add(f'CUSP_{i+1}', float(changes[i]['time_s']) - offset if i < len(changes) else None,
            'recorded measured gear change; include preceding stop in edit')
    context = rows(source / 'context.csv') if adaptive else []
    activation = next((r for r in context if float(r['beta']) > 0), None)
    add('BETA_ACTIVATION', float(activation['sim_time']) - offset if activation else None,
        'first actual beta > 0; parking CARLA clock' if adaptive else 'not applicable to Stock')
    parked = next((r for r in telemetry if r['phase'] == 'PARKED'), None)
    release = park.get('parking_control_release', {})
    stamp = (float(parked['time_s']) - offset if parked else
             float(release['sim_time']) - offset if
             park.get('state') == 'PARKED' and release.get('sim_time') is not None else
             float(telemetry[-1]['time_s']) - offset if park.get('state') == 'PARKED' and
             telemetry[-1]['phase'] == 'PARKED_HOLD' else None)
    add('PARKED', stamp, 'PARKED telemetry or successful result final-hold sample/release')
    return {'source': str(source.resolve()), 'mode': 'adaptive' if adaptive else 'stock',
            'note': 'sim_cue is simulation time, NOT video time. Use wall_epoch_s or visual '
                    'anchors to align recording; unavailable events must be marked manually.',
            'carla_minus_ros_s': offset, 'events': events}


def main():
    """Write new editing notes exclusively; never overwrite existing output."""
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('source', type=Path)
    parser.add_argument('output', type=Path)
    args = parser.parse_args()
    result = extract(args.source)
    with args.output.open('x') as stream:
        yaml.safe_dump(result, stream, sort_keys=False, allow_unicode=True)


if __name__ == '__main__':
    main()
