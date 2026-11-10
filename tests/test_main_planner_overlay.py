"""Only verified planner libraries opt in at startup; existing defaults remain intact."""
import hashlib
import json
from pathlib import Path
import sys

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]/'scripts'))
from main_mission_planner import PACKAGES, verify_build, planner_environment


@pytest.mark.parametrize('change', [None, 'source', 'library', 'tests'])
def test_only_tested_identical_sources_and_binaries_are_accepted(tmp_path, change):
    install = tmp_path/'install'
    source = tmp_path/'original.cpp'
    source.write_text('original source')
    manifest = dict(packages=list(PACKAGES), optimization='-O2', cpp_tests_passed=True,
                    source_sha256={str(source): hashlib.sha256(source.read_bytes()).hexdigest()}, library_sha256={})
    for name in PACKAGES:
        library = install/name/'lib'/('lib'+name+'.so')
        library.parent.mkdir(parents=True)
        library.write_bytes(b'tested binary')
        manifest['library_sha256'][name] = hashlib.sha256(library.read_bytes()).hexdigest()
    if change == 'source':
        source.write_text('changed source')
    elif change == 'library':
        library.write_bytes(b'changed binary')
    elif change == 'tests':
        manifest['cpp_tests_passed'] = False
    (tmp_path/'manifest.json').write_text(json.dumps(manifest))
    if change:
        with pytest.raises(RuntimeError):
            verify_build(install)
    else:
        assert verify_build(install) == manifest


def test_environment_prepends_only_two_plugins_without_mutating_parent(monkeypatch, tmp_path):
    import main_mission_planner as module
    monkeypatch.setattr(module, 'verify_build', lambda _: {})
    original = {'AMENT_PREFIX_PATH': '/original/share', 'LD_LIBRARY_PATH': '/original/lib', 'OTHER': 'unchanged'}
    result = planner_environment(tmp_path, original)
    assert result['AMENT_PREFIX_PATH'].split(':') == [str(tmp_path/p) for p in PACKAGES]+['/original/share']
    assert result['LD_LIBRARY_PATH'].split(':') == [str(tmp_path/p/'lib') for p in PACKAGES]+['/original/lib']
    assert original['AMENT_PREFIX_PATH'] == '/original/share'
    assert result['OTHER'] == 'unchanged'


@pytest.mark.parametrize('enabled', [False, True])
def test_launch_applies_overlay_after_shell_setup_only_when_explicit(monkeypatch, tmp_path, enabled):
    import importlib.util
    from launch import LaunchContext
    import main_mission_planner as module
    root = Path(__file__).resolve().parents[1]
    spec = importlib.util.spec_from_file_location('main_signal_launch',
        root/'ros2_ws/src/project_support/launch/full_mission_signal.launch.py')
    launch = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(launch)
    context = LaunchContext()
    context.launch_configurations.update(project_root=str(root), main_planner_overlay=str(tmp_path) if enabled else '')
    # LaunchContext shares os.environ; restore it after this test as well.
    monkeypatch.setenv('AMENT_PREFIX_PATH', '/sourced/underlay')
    monkeypatch.setattr(module, 'verify_build', lambda _: {})
    actions = launch.main_planner_environment(context)
    for action in actions:
        action.execute(context)
    if enabled:
        assert context.environment['AMENT_PREFIX_PATH'].startswith(str(tmp_path/PACKAGES[0])+':')
        assert context.environment['AMENT_PREFIX_PATH'].endswith('/sourced/underlay')
    else:
        assert actions == []
        assert context.environment['AMENT_PREFIX_PATH'] == '/sourced/underlay'
