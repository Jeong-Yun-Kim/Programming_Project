"""ROS-independent scenario and experiment file utilities."""

import json
import math
from pathlib import Path
import re

import yaml


def safe_name(value):
    if not re.fullmatch(r'[A-Za-z0-9][A-Za-z0-9_-]*', value):
        raise ValueError(f'Invalid controller/scenario name: {value!r}')
    return value


def load_scenario(path, name):
    with Path(path).expanduser().open() as stream:
        document = yaml.safe_load(stream)
    if document.get('schema_version') != 1:
        raise ValueError('Expected scenarios schema_version: 1')
    if name not in document['scenarios']:
        raise ValueError(f'Unknown scenario {name!r}; choose {list(document["scenarios"])}')
    scenario = document['scenarios'][name]
    for pose in [scenario['start_pose'], scenario['goal_pose'], *scenario.get('waypoints', [])]:
        if not all(math.isfinite(float(pose[k])) for k in ('x', 'y', 'z', 'yaw')):
            raise ValueError('Scenario poses must contain finite x/y/z/yaw')
    safe_name(name)
    if scenario['map'] not in ('Town05', 'Town05_Opt'):
        raise ValueError('This baseline requires Town05')
    return scenario


def carla_spawn_string(scenario):
    p = scenario['start_pose']
    # ROS map is right handed; CARLA negates y and yaw.
    return f'{p["x"]},{-p["y"]},{p["z"]},0.0,0.0,{-math.degrees(p["yaw"])}'


def write_json(path, document):
    path = Path(path)
    temporary = path.with_suffix(path.suffix + '.tmp')
    temporary.write_text(json.dumps(document, indent=2, ensure_ascii=False, allow_nan=False) + '\n')
    temporary.replace(path)


def reserve_run(output_dir):
    """Exclusive creation prevents overwriting previous or simultaneous runs."""
    directory = Path(output_dir).expanduser()
    directory.mkdir(parents=True, exist_ok=True)
    index = 1
    while True:
        path = directory / f'run_{index:03d}.csv'
        try:
            return path, path.open('x', newline='')
        except FileExistsError:
            index += 1
