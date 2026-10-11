"""Full mission acceptance must identify the requested reverse maneuver."""
import copy
from pathlib import Path
import sys

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]/'scripts'))
from run_npc_validation import verify_reverse_parking


def evidence():
    changes = [(1, -1), (-1, 1), (1, -1)]
    return dict(target_pose=dict(x=-88., y=59., yaw=.005),
                source_sha256={'reverse.yaml': 'recorded-sha'},
                directions=[1, -1, 1, -1], actual_reverse_movement_observed=True,
                reverse_distance_m=31., segment_motion_distance_m={0: 24., 1: 5., 2: 5., 3: 26.},
                GEAR_CHANGES=[dict(from_gear=a, to_gear=b, speed_mps=0., confirmed_hold_s=.25) for a,b in changes],
                actual_gear_transitions=[dict(from_gear=a, to_gear=b, speed_mps=0.,
                    previous_speed_mps=0., previous_brake=1.) for a,b in changes])


def test_explicit_reverse_mission_requires_matching_reference_and_measured_shifts():
    parking = evidence()
    verify_reverse_parking(parking, dict(goal_pose=parking['target_pose']), 'reverse.yaml', 'recorded-sha')


@pytest.mark.parametrize('problem', ['config', 'goal_yaw', 'forward_only', 'no_motion',
                                   'unexecuted_segment', 'no_actual_gear', 'moving_shift', 'short_confirmation'])
def test_incomplete_reverse_evidence_cannot_mark_full_mission_success(problem):
    parking = evidence()
    maneuver = dict(goal_pose=copy.deepcopy(parking['target_pose']))
    if problem == 'config':
        parking['source_sha256']['reverse.yaml'] = 'different-config'
    elif problem == 'goal_yaw':
        parking['target_pose']['yaw'] += 3.141592653589793
    elif problem == 'forward_only':
        parking['directions'] = [1]
    elif problem == 'no_motion':
        parking['reverse_distance_m'] = 0.
    elif problem == 'unexecuted_segment':
        parking['segment_motion_distance_m'][2] = 0.
    elif problem == 'no_actual_gear':
        parking['actual_gear_transitions'] = []
    elif problem == 'moving_shift':
        parking['actual_gear_transitions'][1]['previous_speed_mps'] = .08
    elif problem == 'short_confirmation':
        parking['GEAR_CHANGES'][0]['confirmed_hold_s'] = .19
    with pytest.raises(RuntimeError, match='Reverse parking'):
        verify_reverse_parking(parking, maneuver, 'reverse.yaml', 'recorded-sha')
