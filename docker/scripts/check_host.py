#!/usr/bin/env python3
"""Read-only host preflight for the project containers (stdlib only).

Checks Docker/Compose, the NVIDIA CDI device, GPU memory, disk space, the
Town05 map inputs, X11, the optional host CARLA package and, above all,
single simulator/control ownership: it fails when a native CARLA server,
Autoware stack, raw-vehicle converter or project runner is alive on this host
(processes inside containers are distinguished by PID namespace).

``--native-identity`` (run from a natively sourced ROS/Autoware shell) also
stores the native v2 source-identity manifests for the container check.

Nothing is started, stopped or modified. ``--out DIR`` writes
``DIR/<UTC>/host_check.json`` (never overwrites).
"""

import argparse
from datetime import datetime, timezone
import hashlib
import json
import os
from pathlib import Path
import shutil
import socket
import subprocess
import sys

ROOT = Path(__file__).resolve().parents[2]
PCD = {'size_bytes': 344193028,
       'sha256': 'ac91aca5a37ad0e01ace3c9aef269b94afb280bf461884feba7c02bb76269a4a'}
# Executables whose presence means another simulator/control owner is alive.
OWNERS = {
    'CarlaUE4-Linux-Shipping': 'CARLA server',
    'autoware_raw_vehicle_cmd_converter_node': 'Autoware raw vehicle converter',
    'component_container': 'Autoware component container',
    'component_container_mt': 'Autoware component container',
    'vehicle_cmd_gate': 'Autoware vehicle command gate',
}
SCRIPTS = ('run_controller_comparison.py', 'run_context_adaptive_nmpc.py', 'run_nmpc_active.py',
           'run_nmpc_parking.py', 'run_parking.py', 'main_full_mission.py', 'autoware_carla_interface',
           'carla_autoware.py')


class Report:
    def __init__(self):
        self.checks = []

    def run(self, name, function):
        try:
            status, detail = function()
        except Exception as error:
            status, detail = 'FAIL', type(error).__name__ + ': ' + str(error)
        self.checks.append({'name': name, 'status': status, 'detail': detail})

    @property
    def failed(self):
        return [c['name'] for c in self.checks if c['status'] == 'FAIL']


def command(*argv, timeout=20):
    out = subprocess.run(argv, capture_output=True, text=True, timeout=timeout)
    return out.returncode, out.stdout.strip(), out.stderr.strip()


def check_docker():
    if not shutil.which('docker'):
        return 'FAIL', 'docker CLI not found'
    code, server, err = command('docker', 'version', '--format', '{{.Server.Version}}')
    _, compose, _ = command('docker', 'compose', 'version', '--short')
    _, root, _ = command('docker', 'info', '--format', '{{.DockerRootDir}}')
    detail = {'server': server or err, 'compose': compose, 'docker_root': root}
    return ('PASS' if code == 0 and compose else 'FAIL'), detail


def check_cdi():
    found = []
    for folder in ('/etc/cdi', '/var/run/cdi', '/run/cdi'):
        for spec in sorted(Path(folder).glob('*.y*ml')) + sorted(Path(folder).glob('*.json')):
            text = spec.read_text(errors='replace')
            if 'nvidia.com/gpu' in text and 'name: all' in text.replace('"', ''):
                found.append(str(spec))
    return ('PASS' if found else 'FAIL'), {
        'specs': found, 'note': 'compose uses devices: [nvidia.com/gpu=all] (CDI)'}


def check_gpu():
    if not shutil.which('nvidia-smi'):
        return 'FAIL', 'nvidia-smi not found'
    code, out, err = command('nvidia-smi', '--query-gpu=name,driver_version,memory.total,memory.free',
                             '--format=csv,noheader,nounits')
    if code:
        return 'FAIL', err
    name, driver, total, free = [v.strip() for v in out.splitlines()[0].split(',')]
    # CARLA Epic needed ~1.2 GB less than the 7,018 MiB free before the 12/12 run.
    status = 'PASS' if int(free) >= 6000 else 'WARN'
    return status, {'gpu': name, 'driver': driver, 'memory_total_mib': int(total),
                    'memory_free_mib': int(free)}


def check_disk(minimum_gib):
    rows = {}
    _, root, _ = command('docker', 'info', '--format', '{{.DockerRootDir}}')
    for label, path in (('checkout', ROOT), ('docker_root', Path(root) if root else None)):
        if path is None:
            continue
        try:
            usage = shutil.disk_usage(path)
        except OSError:  # docker root unreadable by this user: use its filesystem parent
            usage = shutil.disk_usage(path.parent)
        rows[label] = round(usage.free / 2**30, 1)
    low = {k: v for k, v in rows.items() if v < minimum_gib}
    return ('PASS' if not low else 'WARN'), {'free_gib': rows, 'minimum_gib_for_build': minimum_gib}


def own_pid_namespace():
    return os.readlink('/proc/self/ns/pid')


def check_ownership():
    mine = own_pid_namespace()
    native, contained, unknown = [], [], []
    for proc in Path('/proc').glob('[0-9]*'):
        try:
            argv = (proc / 'cmdline').read_bytes().decode(errors='replace').split('\0')
        except OSError:
            continue
        if not argv or not argv[0]:
            continue
        exe = Path(argv[0]).name
        joined = ' '.join(argv)
        names = {Path(a).name for a in argv[1:4]}
        interpreter = exe.startswith('python') or exe in ('bash', 'sh', 'ros2')
        role = OWNERS.get(exe) or (next((s for s in SCRIPTS if s in names), None)
                                   if interpreter else None)
        if not role or proc.name == str(os.getpid()):
            continue
        try:
            namespace = os.readlink(proc / 'ns/pid')
        except OSError:
            namespace = None
        row = {'pid': int(proc.name), 'role': role, 'cmd': joined[:160]}
        (unknown if namespace is None else native if namespace == mine else contained).append(row)
    listening = []
    for port in (2000, 2001):  # CARLA RPC/streaming
        with socket.socket() as sock:
            sock.settimeout(0.3)
            if sock.connect_ex(('127.0.0.1', port)) == 0:
                listening.append(port)
    status = 'PASS' if not native and not unknown and not listening else 'FAIL'
    return status, {'native_owners': native, 'unreadable_owners': unknown,
                    'container_owners': contained, 'host_loopback_ports_in_use': listening,
                    'rule': 'one simulator/control owner: stop native runs before the container stack'}


def sha256(path, chunk=1 << 20):
    digest = hashlib.sha256()
    with Path(path).open('rb') as stream:
        for block in iter(lambda: stream.read(chunk), b''):
            digest.update(block)
    return digest.hexdigest()


def check_maps(map_dir):
    town = Path(map_dir).expanduser() / 'Town05'
    files = {n: (town / n).is_file() for n in ('pointcloud_map.pcd', 'lanelet2_map.osm',
                                               'map_projector_info.yaml')}
    detail = {'dir': str(town), 'files': files}
    if files['pointcloud_map.pcd']:
        pcd = (town / 'pointcloud_map.pcd').resolve()
        detail['pcd'] = {'resolved': str(pcd), 'size_bytes': pcd.stat().st_size, 'sha256': sha256(pcd)}
        detail['pcd_matches_validation'] = {k: detail['pcd'][k] for k in PCD} == PCD
    ok = all(files.values()) and detail.get('pcd_matches_validation')
    return ('PASS' if ok else 'FAIL'), detail


def check_checkout():
    need = ['configs/generated/traffic_signals/Town05/lanelet2_map.osm',
            'configs/generated/traffic_signals/Town05/map_projector_info.yaml',
            'configs/midterm_demo_dds.xml', 'scripts/midterm_demo_env.sh',
            'docker/autoware/autoware_carla_interface_local.patch']
    rows = {n: (ROOT / n).is_file() for n in need}
    return ('PASS' if all(rows.values()) else 'FAIL'), {'root': str(ROOT), 'files': rows}


def check_display():
    display = os.environ.get('DISPLAY')
    if not display:
        return 'WARN', 'DISPLAY unset: windowed CARLA/RViz unavailable (use -RenderOffScreen)'
    number = display.split(':')[-1].split('.')[0]
    have_xauth = bool(shutil.which('xauth'))
    sock = Path('/tmp/.X11-unix/X' + number)
    return ('PASS' if sock.exists() and have_xauth else 'WARN'), {
        'DISPLAY': display, 'socket': sock.exists(), 'xauth_tool': have_xauth}


def check_carla(carla_root):
    if not carla_root:
        return 'SKIP', 'CARLA_HOST_ROOT unset (use the carla service or the project-carla image)'
    root = Path(carla_root).expanduser()
    binary = root / 'CarlaUE4/Binaries/Linux/CarlaUE4-Linux-Shipping'
    version = (root / 'VERSION').read_text().strip() if (root / 'VERSION').is_file() else None
    ok = binary.is_file() and version == '0.9.16'
    return ('PASS' if ok else 'FAIL'), {'root': str(root), 'version': version}


def check_images(image):
    rows = {}
    for name in (image, os.environ.get('AUTOWARE_DEVEL_IMAGE',
                                       'ghcr.io/autowarefoundation/autoware:universe-devel-humble-1.9.0@sha256:a852d894c44f5c8193aa3c345b4cfe38b501febe27e293b36c5906b1eb207bd4'),
                 os.environ.get('CARLA_IMAGE', 'carlasim/carla:0.9.16@sha256:aaf1df22702780ece072069e23d03c4879b002ae028c79744b09c4c7ddbae953')):
        code, out, _ = command('docker', 'image', 'inspect', '--format', '{{.Id}} {{.Size}}', name)
        rows[name] = out if code == 0 else 'absent'
    return 'PASS' if rows[image] != 'absent' else 'WARN', rows


def native_identity(target):
    """Store the native v2 manifests (requires a natively sourced Autoware shell)."""
    sys.path.insert(0, str(ROOT / 'scripts'))
    import nmpc_source_identity as identity
    data = {}
    for scope in identity.SCOPES:
        files = identity.source_manifest(ROOT, scope)
        data[scope] = {'identity': identity.identity_from_manifest(scope, files), 'files': files}
    target.parent.mkdir(parents=True, exist_ok=True)
    temporary = target.with_suffix('.tmp')
    temporary.write_text(json.dumps(data, indent=2, sort_keys=True) + '\n')
    temporary.replace(target)
    return 'PASS', {scope: data[scope]['identity'] for scope in data} | {'file': str(target)}


def main():
    parser = argparse.ArgumentParser(description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('--map-dir', default=os.environ.get('AUTOWARE_MAP_DIR', '~/autoware_data/maps'))
    parser.add_argument('--carla-root', default=os.environ.get('CARLA_HOST_ROOT'))
    parser.add_argument('--image', default=os.environ.get('PROJECT_IMAGE', 'programming-project/nmpc:local'))
    parser.add_argument('--min-build-gib', type=float, default=float(os.environ.get('MIN_BUILD_GIB', 60)))
    parser.add_argument('--native-identity', type=Path, nargs='?',
                        const=ROOT / 'docker/.runtime/native_identity.json')
    parser.add_argument('--out', type=Path)
    args = parser.parse_args()
    report = Report()
    report.run('docker', check_docker)
    report.run('nvidia_cdi_spec', check_cdi)
    report.run('gpu', check_gpu)
    report.run('disk', lambda: check_disk(args.min_build_gib))
    report.run('single_owner', check_ownership)
    report.run('town05_maps', lambda: check_maps(args.map_dir))
    report.run('checkout', check_checkout)
    report.run('display', check_display)
    report.run('host_carla', lambda: check_carla(args.carla_root))
    report.run('images', lambda: check_images(args.image))
    if args.native_identity:
        report.run('native_identity', lambda: native_identity(args.native_identity))
    summary = {'kind': 'host_check', 'utc': datetime.now(timezone.utc).strftime('%Y%m%dT%H%M%S_%fZ'),
               'checkout': str(ROOT), 'failed': report.failed, 'checks': report.checks}
    if args.out:
        folder = args.out / summary['utc']
        folder.mkdir(parents=True, exist_ok=False)
        with (folder / 'host_check.json').open('x') as stream:
            stream.write(json.dumps(summary, indent=2) + '\n')
        print('HOST CHECK EVIDENCE', folder)
    for check in report.checks:
        print(f"{check['status']:4}  {check['name']}")
    if report.failed:
        print('FAILED:', ', '.join(report.failed), file=sys.stderr)
    return 1 if report.failed else 0


if __name__ == '__main__':
    raise SystemExit(main())
