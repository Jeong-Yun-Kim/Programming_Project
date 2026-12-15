#!/usr/bin/env python3
"""Read-only self check of the project container (or the bare image).

``--image-only`` (used during ``docker build``) checks what the image itself
must guarantee: the patched ``autoware_carla_interface`` underlay wins the
ament index, its installed bytes equal the verified native bytes, the Main
planner overlay is verified, pinned Python packages, CasADi + IPOPT, and the
shared libraries of the path optimizer, point-cloud map loader, costmap
generator and behavior velocity planner components (found through the ament
index) actually dlopen with every dependency resolved.

Without it the checkout-dependent runtime is checked as well: private
mounts, NMPC venv link, planner overlay seen from the checkout, Town05 maps,
DDS environment, GPU/Vulkan/X11 visibility, network isolation and the three
v2 source identities (optionally compared label by label with a native
manifest written by ``check_host.py --native-identity``).

Every check is PASS/FAIL/WARN/SKIP; exit code 1 if any FAIL. ``--out DIR``
writes ``DIR/<UTC>/container_check.json`` (never overwrites).
"""

import argparse
from datetime import datetime, timezone
import hashlib
import importlib.metadata as metadata
import json
import os
from pathlib import Path
import shutil
import subprocess
import sys

DOCKER = Path('/opt/project/docker')
UNDERLAY = Path('/opt/project_underlay/install/autoware_carla_interface')
PATCHED_SOURCE = Path('/opt/autoware_src/src/universe/autoware_universe/simulator/autoware_carla_interface')
PLANNER_SCRIPTS = Path('/opt/project_build/scripts')
INTERFACE = 'autoware_carla_interface'
# installed path (relative to the package prefix) -> path in patched.sha256
INSTALLED = {
    'share/autoware_carla_interface/accel_map.csv': 'calibration_maps/accel_map.csv',
    'share/autoware_carla_interface/brake_map.csv': 'calibration_maps/brake_map.csv',
    'share/autoware_carla_interface/steer_map.csv': 'calibration_maps/steer_map.csv',
    'share/autoware_carla_interface/package.xml': 'package.xml',
    'share/autoware_carla_interface/launch/autoware_carla_interface.launch.xml':
        'launch/autoware_carla_interface.launch.xml',
    'share/autoware_carla_interface/config/raw_vehicle_cmd_converter.param.yaml':
        'config/raw_vehicle_cmd_converter.param.yaml',
    'local/lib/python3.10/dist-packages/autoware_carla_interface/carla_ros.py':
        'src/autoware_carla_interface/carla_ros.py',
}
SYSTEM_PACKAGES = {'carla': '0.9.16', 'numpy': '1.26.4', 'pygame': '2.6.1',
                   'transforms3d': '0.4.2', 'PyYAML': '5.4.1', 'matplotlib': '3.5.1',
                   'pytest': '8.4.1'}
# Town05 external point cloud recorded in the 12/12 portability report.
PCD = {'size_bytes': 344193028,
       'sha256': 'ac91aca5a37ad0e01ace3c9aef269b94afb280bf461884feba7c02bb76269a4a'}
PRIVATE = ('.venv', 'build/main_planner_overlay', 'ros2_ws/build', 'ros2_ws/install', 'ros2_ws/log')
# Stack components that failed to load in the Lead's host-backed container on
# 2026-12-15 (libacados.so, libgdal.so.30, libOpenNI.so.0, BLAS alternative).
# package -> rclcpp_components class names; the library comes from the ament
# index, never from a hard-coded path.
COMPONENTS = {
    'autoware_path_optimizer': ('autoware::path_optimizer::PathOptimizer',),
    'autoware_map_loader': ('autoware::map_loader::PointCloudMapLoaderNode',),
    'autoware_costmap_generator': ('autoware::costmap_generator::CostmapGenerator',),
    'autoware_behavior_velocity_planner': (
        'autoware::behavior_velocity_planner::BehaviorVelocityPlannerNode',),
}
# Loaded in a fresh interpreter so a failing static initializer cannot take
# the checker down. ctypes always adds RTLD_NOW: every symbol must bind.
DLOPEN = 'import ctypes, os, sys; ctypes.CDLL(sys.argv[1], mode=os.RTLD_LOCAL)'


def sha256(path, chunk=1 << 20):
    digest = hashlib.sha256()
    with Path(path).open('rb') as stream:
        for block in iter(lambda: stream.read(chunk), b''):
            digest.update(block)
    return digest.hexdigest()


def expected_hashes():
    rows = (DOCKER / 'autoware/patched.sha256').read_text().split('\n')
    return {line.split()[1]: line.split()[0] for line in rows if line.strip()}


class Report:
    def __init__(self):
        self.checks = []

    def add(self, name, status, detail=None):
        self.checks.append({'name': name, 'status': status, 'detail': detail})

    def run(self, name, function):
        try:
            status, detail = function()
        except Exception as error:  # a crashing check is a failed check
            status, detail = 'FAIL', type(error).__name__ + ': ' + str(error)
        self.add(name, status, detail)

    @property
    def failed(self):
        return [c['name'] for c in self.checks if c['status'] == 'FAIL']


def check_underlay():
    from ament_index_python.packages import get_package_prefix
    prefix = Path(get_package_prefix(INTERFACE))
    status = 'PASS' if prefix == UNDERLAY else 'FAIL'
    return status, {'resolved_prefix': str(prefix), 'expected': str(UNDERLAY)}


def check_installed_bytes():
    from ament_index_python.packages import get_package_prefix
    prefix = Path(get_package_prefix(INTERFACE))
    expected = expected_hashes()
    rows = {}
    for installed, source in INSTALLED.items():
        path = prefix / installed
        rows[installed] = 'MATCH' if path.is_file() and sha256(path) == expected[source] else 'DIFF'
    return ('PASS' if set(rows.values()) == {'MATCH'} else 'FAIL'), rows


def check_patched_source():
    expected = expected_hashes()
    rows = {rel: 'MATCH' if sha256(PATCHED_SOURCE / rel) == digest else 'DIFF'
            for rel, digest in expected.items()}
    return ('PASS' if set(rows.values()) == {'MATCH'} else 'FAIL'), rows


def check_planner(install):
    sys.path.insert(0, str(PLANNER_SCRIPTS))
    try:
        from main_mission_planner import verify_build
    finally:
        sys.path.pop(0)
    manifest = verify_build(install)
    return 'PASS', {'install': str(Path(install).resolve()),
                    'library_sha256': manifest['library_sha256'],
                    'cpp_tests_passed': manifest['cpp_tests_passed']}


def check_python():
    found = {}
    for name, version in SYSTEM_PACKAGES.items():
        try:
            found[name] = metadata.version(name)
        except metadata.PackageNotFoundError:
            found[name] = None
    bad = {k: v for k, v in found.items() if v != SYSTEM_PACKAGES[k]}
    return ('PASS' if not bad else 'FAIL'), {'found': found, 'mismatch': bad}


def check_nmpc_venv(python):
    code = ('import importlib.metadata as m, casadi as ca, numpy, carla, rclpy\n'
            'x = ca.SX.sym("x", 2)\n'
            'solver = ca.nlpsol("s", "ipopt", {"x": x, "f": (x[0]-1)**2 + (x[1]+2)**2,'
            ' "g": x[0]+x[1]}, {"print_time": 0, "ipopt.print_level": 0, "ipopt.sb": "yes"})\n'
            'r = solver(x0=[0, 0], lbg=-10, ubg=10)\n'
            'print(m.version("casadi"), numpy.__version__, solver.stats()["return_status"],'
            ' [round(float(v), 6) for v in r["x"].full().ravel()])\n')
    out = subprocess.run([python, '-c', code], capture_output=True, text=True, timeout=60)
    if out.returncode:
        return 'FAIL', out.stderr.strip()[-800:]
    casadi, numpy, status, solution = out.stdout.strip().splitlines()[-1].split(' ', 3)
    ok = (casadi == '3.7.2' and numpy == '1.26.4' and status == 'Solve_Succeeded'
          and solution.strip() == '[1.0, -2.0]')
    return ('PASS' if ok else 'FAIL'), {'python': python, 'casadi': casadi, 'numpy': numpy,
                                        'ipopt_status': status, 'solution': solution.strip()}


def check_rmw():
    from ament_index_python.packages import get_package_prefix
    prefix = get_package_prefix('rmw_cyclonedds_cpp')
    import lanelet2  # noqa: F401  (route tools)
    return 'PASS', {'rmw_cyclonedds_cpp': prefix, 'lanelet2': 'importable'}


def component_libraries(package, classes):
    """rclcpp_components ament index entries ``Class;lib/libX.so`` -> absolute paths."""
    from ament_index_python.resources import get_resource
    content, prefix = get_resource('rclcpp_components', package)
    entries = dict(line.split(';', 1) for line in content.splitlines() if ';' in line)
    missing = [name for name in classes if name not in entries]
    if missing:
        raise LookupError(f'{package}: class not registered in the ament index: {missing}')
    return sorted({str(Path(prefix) / entries[name]) for name in classes})


def load_library(path):
    """Functional load test: dlopen with RTLD_NOW plus the ldd unresolved list."""
    row = {'exists': Path(path).is_file()}
    if not row['exists']:
        row['dlopen'] = 'missing file'
        return False, row
    ldd = subprocess.run(['ldd', path], capture_output=True, text=True, timeout=60)
    row['ldd_not_found'] = sorted({line.split('=>')[0].strip() for line in ldd.stdout.splitlines()
                                   if 'not found' in line})
    out = subprocess.run([sys.executable, '-c', DLOPEN, path], capture_output=True, text=True,
                         timeout=120)
    row['dlopen'] = 'OK' if out.returncode == 0 else (out.stderr.strip().splitlines() or
                                                       [f'exit {out.returncode}'])[-1][-400:]
    return out.returncode == 0 and not row['ldd_not_found'], row


def check_component_libraries():
    rows, ok = {}, True
    for package, classes in COMPONENTS.items():
        for path in component_libraries(package, classes):
            passed, row = load_library(path)
            rows[f'{package}:{Path(path).name}'] = {'path': path, **row}
            ok = ok and passed
    rows['LD_LIBRARY_PATH'] = os.environ.get('LD_LIBRARY_PATH', '')
    rows['scope'] = ('shared-library resolution only; package versions, plugin modules and '
                     'node start-up are not checked here')
    return ('PASS' if ok else 'FAIL'), rows


def check_private_mounts(root):
    rows = {p: os.path.ismount(root / p) for p in PRIVATE}
    return ('PASS' if all(rows.values()) else 'FAIL'), rows


def check_venv_link(root):
    target = (root / '.venv/nmpc').resolve()
    return ('PASS' if target == Path('/opt/nmpc-venv') else 'FAIL'), str(target)


def check_maps():
    town = Path.home() / 'autoware_data/maps/Town05'
    rows = {n: (town / n).is_file() for n in ('pointcloud_map.pcd', 'lanelet2_map.osm',
                                               'map_projector_info.yaml')}
    if not rows['pointcloud_map.pcd']:
        return 'FAIL', {'dir': str(town), 'files': rows}
    pcd = town / 'pointcloud_map.pcd'
    actual = {'size_bytes': pcd.stat().st_size, 'sha256': sha256(pcd)}
    ok = all(rows.values()) and actual == PCD
    return ('PASS' if ok else 'FAIL'), {'dir': str(town), 'files': rows, 'pcd': actual}


def check_repo_maps(root):
    maps = root / 'configs/generated/traffic_signals/Town05'
    rows = {n: (maps / n).is_file() for n in ('lanelet2_map.osm', 'map_projector_info.yaml')}
    rows['dds_config'] = (root / 'configs/midterm_demo_dds.xml').is_file()
    return ('PASS' if all(rows.values()) else 'FAIL'), rows


def check_dds_env(root):
    env = {k: os.environ.get(k) for k in ('RMW_IMPLEMENTATION', 'ROS_DOMAIN_ID', 'CYCLONEDDS_URI',
                                          'ROS_LOCALHOST_ONLY')}
    uri = env['CYCLONEDDS_URI'] or ''
    ok = (env['RMW_IMPLEMENTATION'] == 'rmw_cyclonedds_cpp' and env['ROS_DOMAIN_ID'] == '42'
          and uri == 'file://' + str(root / 'configs/midterm_demo_dds.xml'))
    return ('PASS' if ok else 'FAIL'), env


def check_network():
    interfaces = sorted(p.name for p in Path('/sys/class/net').iterdir())
    return ('PASS' if interfaces == ['lo'] else 'WARN'), {
        'interfaces': interfaces, 'meaning': 'loopback-only namespace isolates DDS/CARLA from the host'}


def check_gpu():
    if not shutil.which('nvidia-smi'):
        return 'FAIL', 'nvidia-smi not injected (CDI device nvidia.com/gpu=all missing?)'
    out = subprocess.run(['nvidia-smi', '--query-gpu=name,driver_version,memory.total,memory.free',
                          '--format=csv,noheader'], capture_output=True, text=True, timeout=30)
    icd = [str(p) for d in ('/etc/vulkan/icd.d', '/usr/share/vulkan/icd.d')
           for p in sorted(Path(d).glob('nvidia*.json'))]
    ok = out.returncode == 0 and bool(icd)
    return ('PASS' if ok else 'FAIL'), {'nvidia_smi': out.stdout.strip() or out.stderr.strip(),
                                        'vulkan_icd': icd}


def check_display():
    display = os.environ.get('DISPLAY')
    if not display:
        return 'WARN', 'DISPLAY unset: only -RenderOffScreen CARLA and headless tools can run'
    number = display.split(':')[-1].split('.')[0]
    socket = Path('/tmp/.X11-unix/X' + number)
    xauth = os.environ.get('XAUTHORITY')
    ok = socket.exists() and (not xauth or Path(xauth).is_file())
    return ('PASS' if ok else 'WARN'), {'DISPLAY': display, 'socket': socket.exists(),
                                        'XAUTHORITY': xauth}


def check_carla_root():
    root = Path(os.environ.get('CARLA_ROOT', '/opt/carla'))
    binary = root / 'CarlaUE4/Binaries/Linux/CarlaUE4-Linux-Shipping'
    version = (root / 'VERSION').read_text().strip() if (root / 'VERSION').is_file() else None
    if not binary.exists():
        return 'SKIP', {'CARLA_ROOT': str(root), 'note': 'no in-container CARLA package; use the carla service'}
    return ('PASS' if version == '0.9.16' else 'FAIL'), {'CARLA_ROOT': str(root), 'version': version}


def check_project_build(root):
    install = root / 'ros2_ws/install/project_support'
    if not install.is_dir():
        return 'WARN', 'project_support not built yet: docker/scripts/exec.sh build'
    return 'PASS', str(install)


def check_identity(root, native_path):
    # nmpc_source_identity imports main_mission_planner lazily, so the
    # checkout's scripts/ must stay importable while manifests are built.
    scripts = str(root / 'scripts')
    sys.path.insert(0, scripts)
    try:
        return _check_identity(root, native_path)
    finally:
        sys.path.remove(scripts)


def _check_identity(root, native_path):
    import nmpc_source_identity as identity
    native = json.loads(Path(native_path).read_text()) if native_path else None
    result, status = {}, 'PASS'
    for scope in identity.SCOPES:
        manifest = identity.source_manifest(root, scope)
        row = {'identity': identity.identity_from_manifest(scope, manifest)}
        if native:
            ref = native[scope]
            row['native_identity'] = ref['identity']
            row['equal'] = ref['identity'] == row['identity']
            row['differing_labels'] = sorted(k for k in set(ref['files']) | set(manifest)
                                             if ref['files'].get(k) != manifest.get(k))
            if not row['equal']:
                status = 'WARN'  # expected for road/full (rebuilt planner .so); needs re-approval
        result[scope] = row
    if not native:
        status = 'WARN'
        result['note'] = 'no native manifest given; identities not compared'
    return status, result


def main():
    parser = argparse.ArgumentParser(description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('--image-only', action='store_true')
    parser.add_argument('--native-identity', type=Path,
                        help='JSON from check_host.py --native-identity')
    parser.add_argument('--out', type=Path, help='parent directory for a new UTC result folder')
    args = parser.parse_args()
    report = Report()
    report.run('underlay_precedence', check_underlay)
    report.run('interface_installed_bytes', check_installed_bytes)
    report.run('interface_patched_source', check_patched_source)
    report.run('planner_overlay_image',
               lambda: check_planner('/opt/project_build/build/main_planner_overlay/current/install'))
    report.run('python_system_packages', check_python)
    report.run('nmpc_venv_casadi_ipopt', lambda: check_nmpc_venv('/opt/nmpc-venv/bin/python'))
    report.run('rmw_and_lanelet2', check_rmw)
    report.run('stack_component_libraries', check_component_libraries)
    if not args.image_only:
        root = Path(os.environ['PROJECT_ROOT'])
        report.run('private_mounts', lambda: check_private_mounts(root))
        report.run('nmpc_venv_link', lambda: check_venv_link(root))
        report.run('planner_overlay_checkout', lambda: check_planner(
            root / 'build/main_planner_overlay/current/install'))
        report.run('town05_maps', check_maps)
        report.run('checkout_signal_maps', lambda: check_repo_maps(root))
        report.run('dds_environment', lambda: check_dds_env(root))
        report.run('network_isolation', check_network)
        report.run('gpu_vulkan', check_gpu)
        report.run('display', check_display)
        report.run('carla_package', check_carla_root)
        report.run('project_support_build', lambda: check_project_build(root))
        report.run('source_identity', lambda: check_identity(root, args.native_identity))
    summary = {'kind': 'container_check', 'image_only': args.image_only,
               'utc': datetime.now(timezone.utc).strftime('%Y%m%dT%H%M%S_%fZ'),
               'failed': report.failed, 'checks': report.checks}
    text = json.dumps(summary, indent=2, sort_keys=False)
    if args.out:
        folder = args.out / summary['utc']
        folder.mkdir(parents=True, exist_ok=False)
        with (folder / 'container_check.json').open('x') as stream:
            stream.write(text + '\n')
        print('CONTAINER CHECK EVIDENCE', folder)
    for check in report.checks:
        print(f"{check['status']:4}  {check['name']}")
    if report.failed:
        print('FAILED:', ', '.join(report.failed), file=sys.stderr)
    return 1 if report.failed else 0


if __name__ == '__main__':
    raise SystemExit(main())
