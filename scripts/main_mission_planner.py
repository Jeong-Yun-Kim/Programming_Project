"""Select verified identical-source planner libraries only at process startup.

Never hot-unload a motion-planning component: the stopped unload trial crashed
its shared container. Main alone opts into
these project-owned prefixes; original Autoware files remain unchanged.
"""
import hashlib
import json
import os
from pathlib import Path

NS = '/planning/scenario_planning/lane_driving/motion_planning'
TARGET = NS+'/motion_velocity_planner'
CONTAINER = NS+'/motion_planning_container/_container'
PACKAGES = ('autoware_motion_velocity_out_of_lane_module',
            'autoware_motion_velocity_road_user_stop_module')
DEFAULT_INSTALL = Path(__file__).resolve().parents[1]/'build/main_planner_overlay/current/install'


def verify_build(install):
    install = Path(install).resolve()
    if not (install.parent/'manifest.json').is_file():
        raise RuntimeError('Build the Main planner overlay first: python3 scripts/build_main_planner_overlay.py')
    manifest = json.loads((install.parent/'manifest.json').read_text())
    if (manifest.get('packages') != list(PACKAGES) or manifest.get('optimization') != '-O2'
            or manifest.get('cpp_tests_passed') is not True or not manifest.get('source_sha256')):
        raise RuntimeError('Unverified planner overlay build')
    for path, expected in manifest['source_sha256'].items():
        if hashlib.sha256(Path(path).read_bytes()).hexdigest() != expected:
            raise RuntimeError('Planner source differs from tested overlay: '+path)
    for name in PACKAGES:
        library = install/name/'lib'/('lib'+name+'.so')
        if hashlib.sha256(library.read_bytes()).hexdigest() != manifest['library_sha256'][name]:
            raise RuntimeError('Planner library differs from tested overlay: '+name)
    return manifest


def planner_environment(install, original=None):
    """Called after ROS setup, before launching any planner process."""
    install = Path(install).resolve()
    verify_build(install)
    prefixes = [install/name for name in PACKAGES]
    env = dict(os.environ if original is None else original)
    env['AMENT_PREFIX_PATH'] = ':'.join(map(str, prefixes))+':'+env.get('AMENT_PREFIX_PATH', '')
    env['LD_LIBRARY_PATH'] = ':'.join(str(p/'lib') for p in prefixes)+':'+env.get('LD_LIBRARY_PATH', '')
    return env
