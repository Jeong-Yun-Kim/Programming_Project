"""
Versioned, stage-scoped source identity for live NMPC admission evidence.

An identity is ``nmpc-source-v2:<scope>:sha256:<digest>``.  The digest covers
the exact bytes of every repository file and installed interface dependency
that the scoped stage executes or whose values it consumes:

* ``parking``: parking-only runner, supervisor, solver, lease/gate, validation.
* ``road``: staged road launcher, NMPC node/gate/ownership, manager, launch,
  verified signal lanelet map/projector, planner overlay libraries and
  calibration.
* ``full``: union of both plus the context runner, audit and passive observer.

Installed dependencies are resolved only through the ament index
(``AMENT_PREFIX_PATH``) and labelled relative to their package prefix, so the
same bytes give the same identity on another machine.  Every missing input
fails closed with ``RuntimeError``.
"""

import hashlib
import json
from pathlib import Path, PurePosixPath
import re

VERSION = 'nmpc-source-v2'
SCOPES = ('road', 'parking', 'full')
INTERFACE = 'autoware_carla_interface'
INSTALLED_PREFIX = 'ament/'

_PKG = 'ros2_ws/src/project_support/project_support/'
_NMPC = _PKG + 'nmpc/'
_LAUNCH = 'ros2_ws/src/project_support/launch/'
_FIXTURE = 'configs/generated/validation/candidate_0136_verified/'

_COMMON = (
    *(_NMPC + n + '.py' for n in (
        '__init__', 'config', 'context', 'context_runtime', 'data', 'evidence_async', 'goal',
        'model', 'reference', 'solver', 'weights')),
    *(_PKG + n + '.py' for n in (
        '__init__', 'hybrid_astar_parking', 'parking_scene', 'parking_speed',
        'reference_adapters', 'reference_trajectory', 'scenarios', 'traffic_signal_mapping')),
    'configs/nmpc_shadow.yaml',
    'configs/context_adaptive_nmpc.yaml',
    'configs/carla.yaml',
    _FIXTURE + 'validation.yaml',
    'scripts/nmpc_source_identity.py',
    # Identity logic dependency: names the planner overlay libraries hashed.
    'scripts/main_mission_planner.py',
)

_PARKING = (
    *(_NMPC + n + '.py' for n in ('parking', 'parking_coordinates', 'parking_gate')),
    *(_PKG + n + '.py' for n in ('parking_control', 'parking_maneuver')),
    *('scripts/' + n for n in (
        'run_parking.py', 'full_mission_parking.py', 'full_mission_autoware.py',
        'select_full_mission_route.py', 'validate_full_mission_route.py',
        'nmpc_parking_lease.py', 'nmpc_parking_log.py', 'nmpc_parking_runtime.py',
        'nmpc_parking_validation.py', 'run_nmpc_parking.py', 'run_nmpc_parking.sh')),
    'configs/parking/reverse_candidate_0136.yaml',
    'configs/parking/reverse_collision_map_20261011.yaml',
    _FIXTURE + 'realistic_parking_scene.yaml',
)

_ROAD = (
    *(_NMPC + n + '.py' for n in (
        'actuator', 'evidence', 'launch_config', 'ownership', 'road_control', 'shadow')),
    *(_PKG + n + '.py' for n in (
        'nmpc_active_node', 'nmpc_road_gate', 'npc_scenario', 'carla_traffic_light_bridge',
        'carla_traffic_light_test_controller', 'traffic_signal_validation',
        'carla_ground_truth_objects', 'demo_hud_data', 'baseline_manager', 'baseline_logger',
        'operation_mode_publisher', 'dummy_planning_inputs')),
    *(_LAUNCH + n for n in (
        'baseline.launch.py', 'experiment.launch.py', 'full_mission_signal.launch.py')),
    'ros2_ws/src/project_support/setup.py',
    *('scripts/' + n for n in (
        'run_nmpc_active.py', 'run_nmpc_active.sh', 'main_full_mission.py',
        'main_mission_speed.py', 'main_mission_telemetry.py', 'main_mission_diagnostics.py',
        'run_npc_validation.py', 'run_full_mission_main.sh',
        'run_full_mission_parking.sh', 'run_full_mission_signal.sh')),
    'configs/nmpc_actuator.yaml',
    'configs/nmpc_steering_map.csv',
    'configs/full_mission_main.yaml',
    'configs/parking_sensor_mapping.yaml',
    _FIXTURE + 'autoware_validation_scenario.yaml',
    'configs/generated/traffic_signals/traffic_signal_mapping.yaml',
    # Verified signal map the Main stack loads (the point cloud stays external).
    'configs/generated/traffic_signals/Town05/lanelet2_map.osm',
    'configs/generated/traffic_signals/Town05/map_projector_info.yaml',
)
# Planner overlay: hash the two loaded libraries under stable labels, not the
# raw build manifest (absolute commands and timestamps change on rebuild).
# main_mission_planner.verify_build still checks the manifest in the stack.
PLANNER_INSTALL = 'build/main_planner_overlay/current/install/'
PLANNER_LABEL = 'planner_overlay/'

_ANALYSIS = tuple('scripts/' + n for n in (
    'analyze_nmpc_active.py', 'analyze_context_adaptive_nmpc.py', 'nmpc_mission_audit.py',
    'observe_nmpc_handoff.py', 'run_context_adaptive_nmpc.py', 'run_context_adaptive_nmpc.sh'))

_SHARE = 'share/' + INTERFACE + '/'
# Real interface actuation maps, tick/control owner and steering-reset/parking
# ownership underlay (patched carla_ros.py). Camera combiner is unrelated.
_INTERFACE_COMMON = (
    _SHARE + 'accel_map.csv',
    _SHARE + 'brake_map.csv',
    _SHARE + 'package.xml',
)
_INTERFACE_PYTHON = (
    '__init__.py', 'carla_autoware.py', 'carla_ros.py',
    *('modules/' + n + '.py' for n in (
        '__init__', 'carla_data_provider', 'carla_utils', 'carla_wrapper',
        'coordinate_transformer', 'ros_publisher_manager', 'sensor_kit_loader',
        'sensor_manager', 'sensor_publish_worker')),
)
_INTERFACE_ROAD = (
    _SHARE + 'steer_map.csv',
    _SHARE + 'launch/autoware_carla_interface.launch.xml',
    _SHARE + 'config/raw_vehicle_cmd_converter.param.yaml',
)

_REPOSITORY = {
    'parking': _COMMON + _PARKING,
    'road': _COMMON + _ROAD,
    'full': _COMMON + _PARKING + _ROAD + _ANALYSIS,
}
_INSTALLED = {
    'parking': _INTERFACE_COMMON,
    'road': _INTERFACE_COMMON + _INTERFACE_ROAD,
    'full': _INTERFACE_COMMON + _INTERFACE_ROAD,
}
_IDENTITY = re.compile(r'^' + re.escape(VERSION) + r':(road|parking|full):sha256:[0-9a-f]{64}$')
_SHA256 = re.compile(r'^[0-9a-f]{64}$')


def _scope(scope):
    if scope not in SCOPES:
        raise ValueError('Unknown source identity scope: ' + repr(scope))
    return scope


def interface_prefix():
    """Installed interface prefix, resolved only through the ament index."""
    try:
        from ament_index_python.packages import get_package_prefix
        return Path(get_package_prefix(INTERFACE))
    except Exception as error:  # ImportError or PackageNotFoundError
        raise RuntimeError('Source identity requires sourced ament package ' + INTERFACE
                           + ': ' + type(error).__name__ + ': ' + str(error)) from error


def interface_share():
    """Interface share directory (calibration maps), from the ament prefix."""
    share = interface_prefix() / 'share' / INTERFACE
    if not share.is_dir():
        raise RuntimeError('Missing ament share directory for ' + INTERFACE)
    return share


def _interface_python(prefix):
    found = sorted(
        p for pattern in ('lib/python3*/site-packages/' + INTERFACE,
                          'local/lib/python3*/dist-packages/' + INTERFACE,
                          'lib/python3*/dist-packages/' + INTERFACE)
        for p in prefix.glob(pattern) if p.is_dir())
    if len(found) != 1:
        raise RuntimeError('Expected exactly one installed python package for ' + INTERFACE
                           + ', found ' + str(len(found)))
    return [str((found[0] / n).relative_to(prefix)) for n in _INTERFACE_PYTHON]


def source_inputs(root, scope='parking'):
    """Ordered ``(label, absolute path)`` pairs covered by ``scope``."""
    root = Path(root)
    scope = _scope(scope)
    inputs = {label: root / label for label in _REPOSITORY[scope]}
    if scope in ('road', 'full'):
        from main_mission_planner import PACKAGES

        for name in PACKAGES:
            library = name + '/lib/lib' + name + '.so'
            inputs[PLANNER_LABEL + library] = root / PLANNER_INSTALL / library
    prefix = interface_prefix()
    for relative in (*_INSTALLED[scope], *_interface_python(prefix)):
        inputs[INSTALLED_PREFIX + INTERFACE + '/' + relative] = prefix / relative
    return sorted(inputs.items())


def _read(label, path):
    try:
        return Path(path).read_bytes()
    except OSError as error:
        raise RuntimeError('Missing source identity input ' + label + ': ' + str(error)) from error


def source_manifest(root, scope='parking'):
    """``{label: sha256}`` of the current bytes of every scoped input."""
    return {label: hashlib.sha256(_read(label, path)).hexdigest()
            for label, path in source_inputs(root, scope)}


def identity_from_manifest(scope, manifest):
    """Versioned identity string for a complete ``{label: sha256}`` manifest."""
    canonical = json.dumps({'version': VERSION, 'scope': _scope(scope), 'files': manifest},
                           sort_keys=True, separators=(',', ':')).encode()
    return VERSION + ':' + scope + ':sha256:' + hashlib.sha256(canonical).hexdigest()


def source_identity(root, scope='parking'):
    """Return the current versioned identity; raise ``RuntimeError`` on missing input."""
    return identity_from_manifest(scope, source_manifest(root, scope))


def is_identity(value, scope=None):
    """Return True only for a well-formed current-version identity (of ``scope``)."""
    match = isinstance(value, str) and _IDENTITY.match(value)
    return bool(match) and (scope is None or match.group(1) == scope)


def write_snapshot(root, scope, target):
    """
    Copy scoped inputs into new ``target``; return the hashed receipt.

    Each file is read once so the stored copy and its receipt hash are the
    same bytes. ``target`` must not exist (evidence is never overwritten).
    """
    target = Path(target)
    target.mkdir()
    receipt = {}
    for label, path in source_inputs(root, scope):
        data = _read(label, path)
        destination = target / label
        destination.parent.mkdir(parents=True, exist_ok=True)
        with destination.open('xb') as stream:
            stream.write(data)
        receipt[label] = hashlib.sha256(data).hexdigest()
    return receipt


def verify_snapshot(snapshot, receipt, *, allow_absent_python=False):
    """
    Strictly compare a stored snapshot with its recorded hashes (read only).

    Returns ``{'problems', 'verified', 'absent_python'}``; no problems means
    every present file is a regular file with exactly its recorded hash,
    every recorded non-Python input is present, nothing unrecorded is stored
    and at least one file was verified. ``allow_absent_python`` (historical
    replay of a data-only archive whose Python was stripped) tolerates, and
    lists, recorded ``.py`` files that are absent. No snapshot file is
    imported or executed.
    """
    snapshot = Path(snapshot)
    result = {'problems': [], 'verified': 0, 'absent_python': []}
    if not isinstance(receipt, dict) or not receipt:
        result['problems'].append('Recorded source receipt is missing or empty')
        return result
    if not snapshot.is_dir():
        result['problems'].append('Recorded source snapshot directory is missing')
        return result
    for label, expected in sorted(receipt.items(), key=lambda item: str(item[0])):
        relative = PurePosixPath(label) if isinstance(label, str) else None
        if (relative is None or relative.is_absolute() or '..' in relative.parts
                or not isinstance(expected, str) or not _SHA256.match(expected)):
            result['problems'].append('Malformed receipt entry: ' + repr(label))
            continue
        path = snapshot / relative
        if not path.exists() and not path.is_symlink():
            if allow_absent_python and relative.suffix == '.py':
                result['absent_python'].append(label)
            else:
                result['problems'].append('Missing snapshot file: ' + label)
        elif path.is_symlink() or not path.is_file():
            result['problems'].append('Snapshot entry is not a regular file: ' + label)
        elif hashlib.sha256(path.read_bytes()).hexdigest() != expected:
            result['problems'].append('Snapshot hash mismatch: ' + label)
        else:
            result['verified'] += 1
    stored = {p.relative_to(snapshot).as_posix() for p in snapshot.rglob('*')
              if p.is_file() or p.is_symlink()}
    result['problems'] += ['Unrecorded snapshot file: ' + p
                           for p in sorted(stored - set(map(str, receipt)))]
    if not result['verified'] and not result['problems']:
        result['problems'].append('No recorded snapshot file could be verified')
    return result


def receipt_digest(receipt):
    """Plain (unversioned) digest of a recorded receipt for audit reports."""
    return hashlib.sha256(json.dumps(receipt, sort_keys=True,
                                     separators=(',', ':')).encode()).hexdigest()
