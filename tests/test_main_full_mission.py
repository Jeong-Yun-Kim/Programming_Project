"""Main scenario isolation, READY portability, config and reversible overrides."""
import copy
import os
from pathlib import Path
import subprocess
import sys
from types import SimpleNamespace as NS

import pytest
import yaml

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT/'scripts'))
from main_full_mission import check_inventory, cleanup_retained, load_config, parse_args
from main_full_mission import verify_removed


def test_main_defaults_and_maneuver():
    config, maneuver, scene = load_config(ROOT/'configs/full_mission_main.yaml')
    assert config['road'] == dict(max_velocity_mps=11.11, carla_wall_step_s=.05)
    assert maneuver.name == 'reverse_candidate_0136.yaml'
    assert scene.name == 'realistic_parking_scene.yaml'
    assert parse_args(['mission', '--keep-parking-scene']).keep_parking_scene
    assert parse_args(['stack', '--rviz', 'false']).rviz == 'false'
    assert parse_args(['clean']).stage == 'clean'


def test_collision_evidence_failure_never_drops_the_contact():
    """Optional diagnostic details must never suppress collision rejection."""
    from main_mission_telemetry import MainTelemetry
    state = NS(collisions=[], sensor=NS(id=7), ego=NS(id=2), phase='PARKING')
    event = NS(frame=123, other_actor=NS(id=0, type_id='static.static'))
    # Missing optional CARLA detail must not suppress the original safety event.
    MainTelemetry.collision_event(state, event)
    assert len(state.collisions) == 1
    assert state.collisions[0]['frame'] == 123
    assert state.collisions[0]['other_type'] == 'static.static'
    assert state.collisions[0]['diagnostic_error']


@pytest.mark.parametrize('args', [['invalid'], ['stack', '--keep-parking-scene'],
                                  ['mission', '--npc'], ['mission', '--config'],
                                  ['stack', 'carla_wall_step_s:=0.1']])
def test_main_rejects_ambiguous_or_unsafe_arguments(args):
    result = subprocess.run(['bash', str(ROOT/'scripts/run_full_mission_main.sh'), *args],
                            capture_output=True, text=True)
    assert result.returncode == 2


@pytest.mark.parametrize('section,key,value', [('npc', 'enabled', True), ('npc', 'enabled', 'false'),
    ('traffic', 'enabled', False), ('road', 'carla_wall_step_s', .1),
    ('road', 'max_velocity_mps', float('nan')), ('road', 'max_velocity_mps', 15.),
    ('road', 'max_velocity_mps', -1.), ('road', 'max_velocity_mps', True)])
def test_config_rejects_invalid_limits(tmp_path, section, key, value):
    document = yaml.safe_load((ROOT/'configs/full_mission_main.yaml').read_text())
    document[section][key] = value
    path = tmp_path/'invalid.yaml'
    path.write_text(yaml.safe_dump(document))
    with pytest.raises(ValueError):
        load_config(path)


def test_inventory_forbids_even_stopped_road_npcs():
    ego = dict(id=1, role='ego_vehicle', speed_mps=0.)
    assert check_inventory([ego]) == [ego]
    for role in ('npc_validation_lead', 'npc_validation_background', 'hero', 'parking_static_left'):
        with pytest.raises(RuntimeError):
            check_inventory([ego, dict(id=2, role=role, speed_mps=0.)])
    pair = [dict(id=i, role='parking_static_'+side, speed_mps=0.)
            for i, side in enumerate(('left', 'right'), 2)]
    assert check_inventory([ego, *pair], parking=True) == [ego]
    with pytest.raises(RuntimeError):
        check_inventory([ego, *pair, pair[0]], parking=True)


def test_read_only_monitor_distinguishes_manager_reset_from_engaged_driving():
    from main_mission_telemetry import MainTelemetry
    state = NS(world=NS(get_snapshot=lambda: NS(timestamp=NS(elapsed_seconds=5.))),
               get_clock=lambda: NS(now=lambda: NS(nanoseconds=5_000_000_000)),
               collisions=[], last_inventory=5., road_done=False, last_sample=0.,
               phase='ROAD_DRIVING', trajectories={}, received={}, engaged=False,
               timing_snapshot=lambda *_: {}, save_stale_diagnostics=lambda *_: None,
               ego=NS(get_velocity=lambda: NS(length=lambda: 1.)))
    # During the existing manager's stopped reset the dropped body can have
    # vertical settling speed before any route exists. No driving has begun.
    MainTelemetry.sample(state)
    state.engaged, state.last_sample = True, 0.
    with pytest.raises(RuntimeError, match='no planning trajectory'):
        MainTelemetry.sample(state)
    MainTelemetry.parking_state(state, NS(data='PARKED'))
    assert state.road_done
    MainTelemetry.parking_state(state, NS(data='ROAD_DRIVING'))
    assert not state.road_done


@pytest.mark.parametrize('direction', [1, -1])
def test_reference_contract_at_main_speed(direction):
    from test_reference_trajectory import road_message
    from project_support.reference_adapters import road_reference
    from project_support.reference_trajectory import FinalGoal
    maximum = load_config(ROOT/'configs/full_mission_main.yaml')[0]['road']['max_velocity_mps']
    message = road_message([(0., 0., 0., direction*maximum),
                            (direction*10., 0., 0., direction*maximum),
                            (direction*20., 0., 0., 0.)])
    reference = road_reference(message, final_goal=FinalGoal('distant', x=100., y=0., yaw=0.))
    assert [p.v_ref for p in reference.points] == [direction*maximum, direction*maximum, 0.]
    assert all(p.curvature == 0. and p.yaw == 0. for p in reference.points)
    assert reference.points[-1].is_stop
    assert not any(p.is_final_goal for p in reference.points)


def test_existing_hud_displays_higher_speed_without_clamping():
    from project_support.demo_hud_render import number
    maximum = load_config(ROOT/'configs/full_mission_main.yaml')[0]['road']['max_velocity_mps']
    assert number(maximum, ' m/s') == '11.1 m/s'
    assert number(8.8907, ' m/s') == '8.9 m/s'


def test_road_summary_excludes_unengaged_reset_and_weights_simulation_time():
    from main_mission_telemetry import MainTelemetry
    def row(t, speed, engaged):
        return dict(simulation_time=t, ego_speed_mps=speed, engaged=engaged,
                    max_trajectory_target_velocity=9., planning_target_velocity=8.,
                    signal_2413='Red', distance_to_2413_stop_line_m=30.,
                    distance_to_2395_stop_line_m=100., parking_approach_distance_m=50.)
    state = NS(rows=[row(0., 20., False), row(.2, 6., True), row(.4, 8., True), row(.6, 0., True)],
               reference_count=3, reference_errors=[], inventory_count=1)
    summary = MainTelemetry.summary(state, {})
    assert summary['max_actual_speed_mps'] == 8.
    assert summary['average_moving_speed_mps'] == pytest.approx(7.)
    assert summary['road_sample_count'] == 3


def test_clean_only_main_recorded_actors_in_same_world(tmp_path, monkeypatch):
    import main_full_mission as main
    monkeypatch.setattr(main, 'RESULTS', tmp_path)
    p = tmp_path/'mission_1/parking/1/result.yaml'
    p.parent.mkdir(parents=True)
    spec = dict(id=22, model='vehicle.lincoln.mkz_2020', pose=dict(x=1., y=2.))
    p.write_text(yaml.safe_dump(dict(scene_kept=True, world_id=9, parking_scene=dict(actors=dict(left=spec)))))
    removed = []
    actor = NS(id=22, type_id=spec['model'], attributes=dict(role_name='parking_static_left'),
               get_transform=lambda: NS(location=NS(x=1., y=-2.)),
               get_velocity=lambda: NS(length=lambda: 0.), destroy=lambda: removed.append(22) or True)
    world = NS(id=10, get_actor=lambda i: actor)
    assert cleanup_retained(world) == []
    world.id = 9
    actor.attributes['role_name'] = 'ego_vehicle'
    with pytest.raises(RuntimeError):
        cleanup_retained(world)
    assert not removed
    actor.attributes['role_name'] = 'parking_static_left'
    assert cleanup_retained(world) == [22]


def test_clean_waits_for_streamed_removal_without_ticking():
    actors = [NS(id=22), NS(id=1)]
    waits = []
    def wait_for_tick(timeout):
        waits.append(timeout)
        actors[:] = [NS(id=1)]
    world = NS(get_actors=lambda: NS(filter=lambda _: actors), wait_for_tick=wait_for_tick)
    verify_removed(world, [22])
    assert waits and [a.id for a in actors] == [1]
    verify_removed(world, [22])  # Already absent is idempotent.
    with pytest.raises(RuntimeError, match='not observable'):
        verify_removed(world, [1], timeout=0.)


def test_parking_ready_without_ripgrep_starts_both_children(tmp_path):
    """Execute the real shell coordinator, replacing only ROS child commands."""
    bins = tmp_path/'bin'
    bins.mkdir()
    for name in ('dirname', 'mkdir', 'date', 'grep', 'setsid', 'sleep', 'tail', 'cat'):
        (bins/name).symlink_to('/usr/bin/'+name)
    fake = bins/'bash'
    fake.write_text('''#!/bin/bash
case "$2" in
  controller) echo 'READY: 2413 RED + 2395 GREEN received' ;;
  handoff|experiment) echo "$2" >> "$TEST_STARTED"; sleep .2 ;;
  *) exit 9 ;;
esac
''')
    fake.chmod(0o755)
    started = tmp_path/'started'
    env = dict(os.environ, PATH=str(bins), TEST_STARTED=str(started),
               PARKING_MISSION_LOG_DIR=str(tmp_path/'logs'))
    result = subprocess.run(['/bin/bash', str(ROOT/'scripts/run_full_mission_parking.sh'), 'mission'],
                            env=env, capture_output=True, text=True, timeout=10.)
    assert result.returncode == 0, result.stdout+result.stderr
    assert set(started.read_text().splitlines()) == {'handoff', 'experiment'}
    assert 'command not found' not in result.stderr


@pytest.mark.parametrize('failure', [None, 'load', 'readback'])
def test_max_vel_only_reload_and_exact_restore(tmp_path, monkeypatch, failure):
    from main_mission_speed import SmootherOverride, TARGET
    from rclpy.parameter import Parameter
    from ament_index_python import packages
    remaps = {'~/input/trajectory': '/input', '~/output/trajectory': '/output',
              '~/input/acceleration': '/accel', '~/input/operation_mode_state': '/mode',
              '~/input/external_velocity_limit_mps': '/limit', '~/output/current_velocity_limit_mps': '/current'}
    launch = tmp_path/'launch/scenario_planning/scenario_planning.launch.xml'
    launch.parent.mkdir(parents=True)
    launch.write_text('<launch><composable_node name="velocity_smoother" pkg="autoware_velocity_smoother" '
                      'plugin="autoware::velocity_smoother::VelocitySmootherNode">'+''.join(
                          f'<remap from="{k}" to="{v}"/>' for k, v in remaps.items())+'</composable_node></launch>')
    monkeypatch.setattr(packages, 'get_package_share_directory', lambda _: str(tmp_path))
    original = dict(max_vel=4.17, **{'normal.max_acc': 1., 'enable_lateral_acc_limit': True})
    current = dict(original)
    node = NS(current_limit=4.17,
              get_publisher_names_and_types_by_node=lambda *_: [(v, []) for k,v in remaps.items() if '/output/' in k],
              get_subscriber_names_and_types_by_node=lambda *_: [(v, []) for k,v in remaps.items() if '/input/' in k])
    instance = SmootherOverride(node, tmp_path, lambda _: None)
    identity = [1]
    def parameters():
        observed = dict(current)
        if failure == 'readback' and observed['max_vel'] != original['max_vel'] and identity[0] == 2:
            observed['normal.max_acc'] = 2.
        return {k: Parameter(k, value=v).get_parameter_value() for k,v in observed.items()}, observed
    instance.parameters = parameters
    instance.component_id = lambda: identity[0]
    def call(kind, service, req):
        if service.endswith('/set_parameters_atomically'):
            current['max_vel'] = req.parameters[0].value.double_value
            return NS(result=NS(successful=True, reason=''))
        if service.endswith('/unload_node'):
            identity[0] = None
            return NS(success=True)
        if service.endswith('/load_node'):
            from rclpy.parameter import parameter_value_to_python
            values = {p.name: parameter_value_to_python(p.value) for p in req.parameters}
            assert req.remap_rules == [k+':='+v for k,v in remaps.items()]
            if failure == 'load' and values['max_vel'] != original['max_vel']:
                return NS(success=False, error_message='injected')
            current.clear()
            current.update(values)
            identity[0] = 2 if values['max_vel'] != original['max_vel'] else 3
            return NS(success=True, unique_id=identity[0])
        raise AssertionError(service)
    instance.call = call
    if failure:
        with pytest.raises(RuntimeError):
            instance.apply(11.11)
    else:
        instance.apply(11.11)
        assert current == dict(original, max_vel=11.11)
    instance.restore()
    assert current == original
    assert instance.report['restored']
    assert yaml.safe_load((tmp_path/'velocity_smoother_restored.yaml').read_text())[TARGET]['ros__parameters'] == original
