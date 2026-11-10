"""Independent raw-evidence audit; no ROS/CARLA calls or mutations."""
import argparse
import csv
import hashlib
import json
import math
from pathlib import Path
import sys
import yaml

parser = argparse.ArgumentParser()
parser.add_argument('run', type=Path)
parser.add_argument('output', type=Path)
args = parser.parse_args()
root = Path.cwd()
sys.path.insert(0, str(root/'ros2_ws/src/project_support'))
from project_support.traffic_signal_mapping import project
r = yaml.safe_load((args.run/'result.yaml').read_text())
assert r['status'] == 'SUCCESS', r['status']
assert not r['cleanup_errors'] and not r['collisions']
assert r['fixed_delta_seconds'] == r['wall_step_s'] == .05
params = []
for name in ('original', 'main_readback', 'restored'):
    params.append(next(iter(yaml.safe_load((args.run/f'velocity_smoother_{name}.yaml').read_text()).values()))['ros__parameters'])
assert params[0] == params[2]
assert {k for k in params[0] if params[0][k] != params[1][k]} == {'max_vel'}
assert params[1]['max_vel'] == r['config']['road']['max_velocity_mps']
rows = [v for v in csv.DictReader((args.run/'road_telemetry.csv').open()) if v['engaged'] == 'True']
candidate = yaml.safe_load((root/'configs/generated/validation/candidate_0136_verified/validation.yaml').read_text())['candidate']
a, b = candidate['first_curve']['end_distance_m'], candidate['second_curve']['start_distance_m']
straight = [v for v in rows if a < float(v['route_s_m']) < b]
actual = max(float(v['ego_speed_mps']) for v in straight)
assert actual > 8.
refmax = 0.
references = 0
for line in (args.run/'road_reference.jsonl').open():
    snapshot = json.loads(line)
    references += 1
    for p in snapshot['points']:
        assert math.isfinite(p['curvature']) and p['is_stop'] == (p['v_ref'] == 0)
        assert not p['is_final_goal']
        if a < project(p, candidate['reference_path'])['s_m'] < b:
            refmax = max(refmax, p['v_ref'])
assert refmax > 4.67
assert max(float(v['max_trajectory_target_velocity']) for v in rows) <= params[1]['max_vel'] + .01
inventory = [json.loads(v) for v in (args.run/'actor_inventory.jsonl').read_text().splitlines()]
road_inventory = [v for v in inventory if v['phase'] == 'ROAD_DRIVING']
assert road_inventory
assert all([a['role'] for a in v['vehicles']] == ['ego_vehicle'] for v in road_inventory)
s = r['signal']
assert s['status'] == 'TRAFFIC_SIGNAL_VERIFIED' and not s['restoration_errors']
assert not s['red_overshoot'] and s['signal_2395_green_pass'] and s['stop_line_crossing_green']
signal_rows = list(csv.DictReader(next((args.run/'signal').glob('*/traffic_signal_validation.csv')).open()))
assert {v['route_uuid'] for v in signal_rows} == {s['route_uuid']}
assert all(v['signal_fresh'] == 'True' for v in signal_rows)
p = r['parking']
assert p['state'] == 'PARKED' and p['directions'] == [1, -1, 1, -1]
assert p['collision_count'] == 0 and p['minimum_clearance_m'] > 0
assert p['PARKING_FINAL_POSITION_ERROR'] <= .2 and p['PARKING_FINAL_YAW_ERROR'] <= 4
assert p['final_speed_mps'] <= .05 and p['stable_goal_hold_s'] >= 1
assert p['final_slot_valid'] and p['barriers_restored'] and not p['cleanup_errors']
assert p['handoff']['road_cleanup_complete'] and p['handoff']['stable_seconds'] >= .5
assert set(p['parking_scene']['actors']) == {'left', 'right'}
assert [(e['from_gear'], e['to_gear']) for e in p['actual_gear_transitions']] == [(1,-1),(-1,1),(1,-1)]
assert all(max(e['speed_mps'], e['previous_speed_mps']) < .08 and e['previous_brake'] >= .99 for e in p['actual_gear_transitions'])
assert all(e['confirmed_hold_s'] >= .2 for e in p['GEAR_CHANGES'])
assert all(p['segment_motion_distance_m'][i] > .5 for i in range(4))
result = dict(status='PASS', run=str(args.run), straight_actual_peak_mps=actual,
              straight_reference_peak_mps=refmax, reference_snapshots=references,
              road_inventory_samples=len(road_inventory), moving_road_npcs=0,
              signal_route_uuid=s['route_uuid'], physical_directions=p['directions'],
              original_parameters_restored=True,
              result_sha256=hashlib.sha256((args.run/'result.yaml').read_bytes()).hexdigest())
with args.output.open('x') as f:
    json.dump(result, f, indent=2)
print(json.dumps(result, indent=2))
