"""Independent audit of raw live telemetry; creates a new aggregate file only."""
import csv
import hashlib
import json
import math
import sys
from pathlib import Path
import yaml


def audit(folder):
    folder = Path(folder)
    result = yaml.safe_load((folder/'result.yaml').read_text())
    with (folder/'telemetry.csv').open() as f:
        rows = [{k: v if k == 'phase' else float(v) for k, v in r.items()}
                for r in csv.DictReader(f)]
    checks = dict(path=result['PARKING_PATH'] == 'SUCCESS',
                  drive=result['PARKING_DRIVE'] == 'SUCCESS',
                  directions=result['directions'][0] == 1 and result['directions'][-1] == -1,
                  cusp=len(result['cusps']) == len(result['segments'])-1 >= 1,
                  collisions=result['collision_count'] == 0,
                  slot=result.get('final_slot_valid') is True,
                  cleanup=not result['cleanup_errors'],
                  forward=result['forward_distance_m'] > .5,
                  reverse=result['reverse_distance_m'] > .5,
                  every_segment=all(result['segment_motion_distance_m'].get(i, 0) > .5 for i in range(len(result['segments']))),
                  clearance='swept_drive' in result and result['minimum_clearance_m'] > 0)
    physical = {1: 0., -1: 0.}
    for a, b in zip(rows, rows[1:]):
        delta_yaw = math.atan2(math.sin(b['yaw']-a['yaw']), math.cos(b['yaw']-a['yaw']))
        heading = a['yaw']+delta_yaw/2
        displacement = (b['x']-a['x'])*math.cos(heading)+(b['y']-a['y'])*math.sin(heading)
        direction = 1 if displacement > 0 else -1
        if a['phase'] == 'FOLLOW' and a['segment'] == b['segment'] and a['actual_gear'] == b['actual_gear'] == direction:
            physical[direction] += abs(displacement)
    checks['raw_motion_matches_report'] = (physical[-1] > .5 and physical[1] > .5
        and abs(physical[-1]-result['reverse_distance_m']) < 1e-6
        and abs(physical[1]-result['forward_distance_m']) < 1e-6)
    shift_audits = []
    for i, row in enumerate(rows):
        if i and row['actual_gear'] != rows[i-1]['actual_gear']:
            before = rows[i-1]
            safe = max(row['speed_mps'], before['speed_mps']) < .08 and before['brake'] >= .99
            shift_audits.append(dict(time_s=row['time_s'], from_gear=before['actual_gear'],
                                     to_gear=row['actual_gear'], speed_mps=row['speed_mps'],
                                     previous_speed_mps=before['speed_mps'], safe=safe))
    checks['actual_shifts'] = bool(shift_audits) and all(s['safe'] for s in shift_audits)
    request_audits = []
    for request in result['gear_requests']:
        if request['from_gear'] == request['to_gear']:
            continue
        preceding = [r for r in rows if r['time_s'] <= request['time_s']]
        stable = []
        for r in reversed(preceding):
            if r['speed_mps'] >= .08 or r['brake'] < .99:
                break
            stable.append(r)
        duration = request['time_s']-stable[-1]['time_s'] if stable else 0.
        request_audits.append(dict(**request, measured_braked_stop_s=duration))
    checks['stable_stop_before_request'] = bool(request_audits) and all(
        s['measured_braked_stop_s'] >= .3 for s in request_audits)
    confirmations = []
    for shift in shift_audits:
        throttle = next(i for i, r in enumerate(rows) if r['time_s'] >= shift['time_s']
                        and r['requested_gear'] == shift['to_gear'] and r['throttle'] > 0)
        braked = []
        for r in reversed(rows[:throttle]):
            if r['actual_gear'] != shift['to_gear'] or r['brake'] < .99 or r['speed_mps'] >= .08:
                break
            braked.append(r)
        confirmations.append((rows[throttle]['time_s']-braked[-1]['time_s']) if braked else 0.)
    checks['confirmation_before_throttle'] = bool(confirmations) and all(d >= .2 for d in confirmations)
    valid_hold = []
    for r in reversed(rows):
        if (r['phase'] != 'PARKED_HOLD' or r['goal_error_m'] > .20
                or r['yaw_error_deg'] > 4. or r['speed_mps'] > .05
                or r['brake'] < .99 or r['actual_gear'] != -1):
            break
        valid_hold.append(r)
    hold_s = rows[-1]['time_s']-valid_hold[-1]['time_s'] if valid_hold else 0.
    checks['continuous_final_hold'] = hold_s >= 1.
    return dict(folder=str(folder), checks=checks, passed=all(checks.values()),
                source_sha256={name: hashlib.sha256((folder/name).read_bytes()).hexdigest()
                               for name in ('result.yaml', 'telemetry.csv', 'path.yaml', 'collision_map.yaml')},
                initial_pose=[rows[0][k] for k in ('x', 'y', 'yaw')],
                world_id=result['world_id'], vehicle=result['vehicle'],
                frames=[int(rows[0]['frame']), int(rows[-1]['frame'])],
                config_and_code=result.get('source_sha256'), runtime=result.get('runtime'),
                gear_changes=shift_audits, gear_requests=request_audits,
                actual_gear_confirmation_before_throttle_s=confirmations,
                directions=result['directions'], cusps=result['cusps'],
                final_stable_hold_s=hold_s,
                forward_distance_m=result['forward_distance_m'], reverse_distance_m=result['reverse_distance_m'],
                max_reverse_speed_mps=result['max_reverse_speed_mps'],
                final_position_error_m=rows[-1]['goal_error_m'], final_yaw_error_deg=rows[-1]['yaw_error_deg'],
                final_speed_mps=rows[-1]['speed_mps'], minimum_clearance_m=result['minimum_clearance_m'],
                clearances=result.get('swept_drive', {}).get('conservative_clearance_m'),
                collisions=result['collision_count'])


if __name__ == '__main__':
    audits = [audit(folder) for folder in sys.argv[2:]]
    output = dict(runs=audits, all_passed=all(a['passed'] for a in audits))
    if len(audits) > 1:
        output['identical_sources'] = all(a['config_and_code'] == audits[0]['config_and_code'] for a in audits)
        output['initial_pose_spread'] = [max(a['initial_pose'][i] for a in audits)-min(a['initial_pose'][i] for a in audits) for i in range(3)]
        output['identical_runtime_and_vehicle'] = all(
            all(a[k] == audits[0][k] for k in ('runtime', 'world_id', 'vehicle')) for a in audits)
        output['distinct_sequential_runs'] = all(a['frames'][1] < b['frames'][0] for a,b in zip(audits,audits[1:]))
        output['same_initial_pose'] = max(output['initial_pose_spread']) == 0.
        output['all_passed'] &= all(output[k] for k in (
            'identical_sources', 'identical_runtime_and_vehicle', 'distinct_sequential_runs', 'same_initial_pose'))
        output['outcome_ranges'] = {k: [min(a[k] for a in audits), max(a[k] for a in audits)] for k in (
            'final_position_error_m', 'final_yaw_error_deg', 'final_speed_mps', 'minimum_clearance_m', 'reverse_distance_m')}
    with Path(sys.argv[1]).open('x') as stream:
        json.dump(output, stream, indent=2)
    print(json.dumps(output, indent=2))
    sys.exit(0 if output['all_passed'] else 1)
