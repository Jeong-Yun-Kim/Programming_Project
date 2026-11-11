"""Acceptance must reject corrupted scheduler evidence, not just solver failures."""

from dataclasses import asdict
from pathlib import Path
import sys

import pytest

ROOT = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(ROOT / 'scripts'), str(ROOT / 'ros2_ws/src/project_support')]
from analyze_context_adaptive_nmpc import context_checks  # noqa: E402,I100
from project_support.nmpc.context import load_context_config  # noqa: E402


def evidence():
    policy, provider = load_context_config(ROOT / 'configs/context_adaptive_nmpc.yaml')
    row = dict(
        asdict(provider.weights(0.0)),
        alpha=0.0,
        beta=0.0,
        sim_time=0.0,
        final_goal_valid=False,
        final_segment=False,
        goal_in_horizon=False,
        trajectory_match=True,
        weight_mode='fixed',
        actual_beta=0.0,
    )
    row.update({'actual_' + k: v for k, v in asdict(provider.fixed).items()})
    row.update({'goal_' + k + '_weight': v for k, v in provider.goal_weights.items()})
    row.update({'effective_goal_' + k + '_weight': 0.0 for k in provider.goal_weights})
    return row, policy, provider


@pytest.mark.parametrize(
    'key,value,counter',
    [
        ('beta', 0.1, 'false_beta'),
        ('q_y', 10.0, 'weight_bound_violation'),
        ('terminal_y', 16.0, 'weight_bound_violation'),
        ('effective_goal_position_weight', 16.0, 'weight_bound_violation'),
        ('goal_yaw_weight', 24.0, 'weight_bound_violation'),
        ('solver_time_ms', float('nan'), 'nonfinite'),
        ('actual_beta', 0.1, 'active_injection_mismatch'),
        ('actual_q_y', 4.8, 'active_injection_mismatch'),
    ],
)
def test_acceptance_detects_corruption(key, value, counter):
    row, policy, provider = evidence()
    assert all(v == 0 for v in context_checks([[row]], policy, provider).values())
    row[key] = value
    assert context_checks([[row]], policy, provider)[counter] > 0


def test_acceptance_detects_unbounded_filter_jump():
    row, policy, provider = evidence()
    next_row = dict(row, sim_time=0.1, alpha=1.0)
    assert context_checks([[row, next_row]], policy, provider)['alpha_slew_violation'] == 1
