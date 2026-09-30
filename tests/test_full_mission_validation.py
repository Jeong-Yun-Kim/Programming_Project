"""Physical validation evidence must not overclaim success or lose cleanup."""
import math
import sys
from pathlib import Path
from types import SimpleNamespace as NS

import numpy as np
import pytest

sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'scripts'))
import validate_full_mission_route as validation


def test_frozen_candidate_path_and_probe_endpoint_headings():
    c=validation.load_candidate(validation.ROOT/'configs/generated/conditional/full_mission_01_shortlist.yaml','candidate_0136')
    assert len(c['reference_path'])==128
    assert c['reference_path'][0]['x']==c['start_pose']['x']
    assert c['reference_path'][-1]['y']==c['parking']['approach_pose']['y']
    path=validation.probe_path(c['parking'])
    for point,key in [(path[0],'approach_pose'),(path[-1],'goal_pose')]:
        assert point==pytest.approx([c['parking'][key]['x'],c['parking'][key]['y']])
    for delta,key in [(path[1]-path[0],'approach_pose'),(path[-1]-path[-2],'goal_pose')]:
        yaw=math.atan2(delta[1],delta[0]);expected=c['parking'][key]['yaw']
        assert abs((yaw-expected+math.pi)%(2*math.pi)-math.pi)<.03
    assert all(np.linalg.norm(b-a)<.5 for a,b in zip(path,path[1:]))


def test_collision_or_incomplete_drive_cannot_pass():
    samples=[dict(pitch_deg=2,roll_deg=3,z=.2,speed_mps=1,goal_distance_m=.4)]
    assert validation.summarize_trial(samples,[],True)['status']=='passed'
    assert validation.summarize_trial(samples,[dict(other_type='static')],True)['status']=='failed'
    assert validation.summarize_trial(samples,[],False)['status']=='failed'
    assert validation.summarize_trial([],[],True)['status']=='not_verified'


def test_sensor_stop_failure_still_destroys_both_actors():
    calls=[]
    def stop(): raise RuntimeError('sensor disconnected')
    sensor=NS(stop=stop,destroy=lambda:calls.append('sensor') or True)
    vehicle=NS(destroy=lambda:calls.append('vehicle') or True)
    assert validation.destroy_probe_actors(sensor,vehicle)==['sensor disconnected']
    assert calls==['sensor','vehicle']


def test_barrier_width_uses_rotated_extents_not_origin_spacing():
    objects=[NS(bounding_box=NS(location=NS(x=0,y=y),rotation=NS(yaw=90),extent=NS(x=1.75,y=.06))) for y in (-2.2,2.2)]
    assert validation.closed_barrier_gap(objects,dict(yaw=math.pi))==pytest.approx(.9)


def test_verdict_requires_physical_success_cleanup_and_barrier_restoration():
    report=dict(vehicle_probe=dict(status='passed',actors_destroyed=True),slot_clearance={'samples':35},
                temporary_barriers_hidden=True,barriers_restored=False,autoware=dict(status='not_verified'))
    assert validation.physical_verdict(report)=='not_verified'
    report['barriers_restored']=True
    assert validation.physical_verdict(report)=='CONDITIONALLY VERIFIED'
    report['capture']={'error':'renderer unavailable'}
    assert validation.physical_verdict(report)=='CONDITIONALLY VERIFIED'
    report['vehicle_probe']['actors_destroyed']=False
    assert validation.physical_verdict(report)=='not_verified'
    report['vehicle_probe']['actors_destroyed']=True
    report['temporary_barriers_hidden']=False
    report['autoware']['status']='trajectory_generated'
    assert validation.physical_verdict(report)=='VERIFIED'
