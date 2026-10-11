"""Read-only final ownership/scene inventory; never ticks or controls actors."""
import hashlib
import json
from datetime import datetime, timezone
from pathlib import Path
import sys
import carla
import psutil

sys.path.insert(0, 'ros2_ws/src/project_support')
from project_support.parking_scene import snapshot_ready

session = Path(__file__).parent
client = carla.Client('127.0.0.1', 2000)
client.set_timeout(5.)
world = client.get_world()
snapshot_ready(world)
vehicles = list(world.get_actors().filter('vehicle.*'))
egos = [a for a in vehicles if a.attributes.get('role_name') == 'ego_vehicle']
assert len(egos) == 1
ego = egos[0]
control = ego.get_control()
owned_left = [a.id for a in vehicles if a.attributes.get('role_name', '').startswith(('npc_validation_', 'parking_static_'))]
processes = []
for proc in psutil.process_iter(['pid', 'name', 'cmdline']):
    args = proc.info['cmdline'] or []
    if proc.info['name'] == 'CarlaUE4-Linux-S' or any(Path(a).name == 'CarlaUE4-Linux-Shipping' for a in args):
        processes.append(dict(kind='carla_server', pid=proc.pid, command=args))
    elif any(Path(a).name in ('autoware_carla_interface',) for a in args):
        processes.append(dict(kind='carla_interface', pid=proc.pid, command=args))
protected = {}
for name in ('protected_hashes.json', 'road_stack_source_hashes.json'):
    hashes = json.loads((session/name).read_text())
    protected[name] = dict(count=len(hashes), unchanged=all(
        Path(p).is_file() and hashlib.sha256(Path(p).read_bytes()).hexdigest() == sha
        for p, sha in hashes.items()))
report = dict(phase='after_parking_release_stock_disengaged', parking_hold_audit='stage_e_audit.json',
    diagnostic_correction='Initial checker assumed carla_ros executable and brake=1 after parking ownership release; installed executable and Stock idle differ. Parking safety acceptance remains unchanged.', utc=datetime.now(timezone.utc).isoformat(), world_id=world.id,
    server_version=client.get_server_version(), map=world.get_map().name,
    frame=world.get_snapshot().frame, synchronous=world.get_settings().synchronous_mode,
    fixed_delta_seconds=world.get_settings().fixed_delta_seconds,
    ego_id=ego.id, ego_speed_mps=ego.get_velocity().length(),
    ego_control=dict(gear=control.gear, throttle=control.throttle, brake=control.brake),
    retained_fixture_npc_actors=owned_left, processes=processes, protected_files=protected)
report['passed'] = (ego.id == 219 and report['ego_speed_mps'] <= .05
    and control.throttle == 0 and control.brake > 0 and not owned_left
    and sum(p['kind'] == 'carla_server' for p in processes) == 1
    and sum(p['kind'] == 'carla_interface' for p in processes) == 1
    and any('-quality-level=Epic' in p['command'] for p in processes)
    and all(p['unchanged'] for p in protected.values()))
with (session/'postflight_stock_idle.json').open('x') as stream:
    json.dump(report, stream, indent=2)
print(json.dumps(report, indent=2))
assert report['passed']
