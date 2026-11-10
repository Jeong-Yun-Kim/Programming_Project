#!/usr/bin/env python3
"""Build two unchanged Autoware plugins in project-owned storage, with -O2."""
import argparse
from datetime import datetime, timezone
import hashlib
import json
import os
from pathlib import Path
import subprocess

from main_mission_planner import PACKAGES

ROOT = Path(__file__).resolve().parents[1]
BASE = ROOT/'build/main_planner_overlay'


def source_hashes(source):
    return {str(p): hashlib.sha256(p.read_bytes()).hexdigest()
            for name in PACKAGES for p in sorted((source/name).rglob('*')) if p.is_file()}


def activate(build):
    current = BASE/'current'
    BASE.mkdir(parents=True, exist_ok=True)
    if current.exists() and not current.is_symlink():
        raise RuntimeError('Refusing to replace an existing directory: '+str(current))
    temporary = BASE/('current_'+datetime.now(timezone.utc).strftime('%Y%m%dT%H%M%S_%fZ'))
    temporary.symlink_to(build, target_is_directory=True)
    temporary.replace(current)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--autoware-root', type=Path, default=Path.home()/'autoware')
    args = parser.parse_args()
    source = args.autoware_root.resolve()/'src/universe/autoware_universe/planning/motion_velocity_planner'
    if not all((source/name/'CMakeLists.txt').is_file() for name in PACKAGES):
        raise RuntimeError('Expected original planner plugin sources under '+str(source))
    build = BASE/datetime.now(timezone.utc).strftime('%Y%m%dT%H%M%S_%fZ')
    build.mkdir(parents=True, exist_ok=False)
    before = source_hashes(source)
    (build/'source_before.json').write_text(json.dumps(before, indent=2))
    # This Humble installation also exports a different gtest header through its
    # root include directory. Match the headers to ament's gtest_vendor sources.
    headers = build/'gtest_vendor_headers.cmake'
    headers.write_text('cmake_language(DEFER CALL include_directories BEFORE SYSTEM '
                       '/opt/ros/humble/src/gtest_vendor/include)\n')
    common = ['--base-paths', *[str(source/name) for name in PACKAGES],
              '--build-base', str(build/'build'), '--install-base', str(build/'install'),
              '--executor', 'sequential', '--event-handlers', 'console_cohesion+']
    commands = [
        ['colcon', '--log-base', str(build/'build_log'), 'build', *common, '--cmake-args',
         '-DCMAKE_BUILD_TYPE=Release', '-DCMAKE_CXX_FLAGS_RELEASE=-O2',
         '-DCMAKE_C_FLAGS_RELEASE=-O2', '-DBUILD_TESTING=ON',
         *[f'-DCMAKE_PROJECT_{name}_INCLUDE={headers}' for name in PACKAGES]],
        ['colcon', '--log-base', str(build/'test_log'), 'test', *common,
         '--return-code-on-test-failure', '--ctest-args', '-R', '^test_'],
        ['colcon', 'test-result', '--test-result-base', str(build/'build'), '--verbose'],
    ]
    (build/'commands.json').write_text(json.dumps(commands, indent=2))
    try:
        for command in commands:
            subprocess.run(command, cwd=build, check=True,
                           env=dict(os.environ, CMAKE_BUILD_PARALLEL_LEVEL='2', MAKEFLAGS='-j2'))
    finally:
        after = source_hashes(source)
        (build/'source_after.json').write_text(json.dumps(after, indent=2))
        if after != before:
            raise RuntimeError('Original source changed during isolated build')
    manifest = dict(packages=list(PACKAGES), optimization='-O2', cpp_tests_passed=True,
                    source_sha256=before, library_sha256={name: hashlib.sha256(
                        (build/'install'/name/'lib'/('lib'+name+'.so')).read_bytes()).hexdigest()
                        for name in PACKAGES}, commands=commands)
    (build/'manifest.json').write_text(json.dumps(manifest, indent=2))
    activate(build)
    print('Verified Main planner overlay:', build)


if __name__ == '__main__':
    main()
