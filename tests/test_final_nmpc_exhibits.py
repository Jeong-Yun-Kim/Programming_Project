"""Check plotted denominators and selected objective predictions against published receipts."""

import csv
import math
from pathlib import Path
from statistics import mean

import pytest


STUDY = Path(__file__).resolve().parents[1] / "docs/studies"
DATA = STUDY / "final_nmpc/data"


def rows(path):
    with path.open() as f:
        return list(csv.DictReader(f))


def test_published_r2_errors_and_effort_are_paired():
    official = {r["run_id"]: r for r in rows(STUDY / "nmpc_ablation/tables/runs.csv")}
    road = [r for r in rows(DATA / "road.csv") if r["scenario"] == "R2"]
    assert sorted((r["block"], r["mode"]) for r in road) == [
        ("1", "A"),
        ("1", "F"),
        ("2", "A"),
        ("2", "F"),
    ]
    for r in road:
        for key in (
            "cte_rmse_m",
            "command_jerk_rms_mps3",
            "wheel_rate_rms_radps",
            "yaw_rmse_deg",
            "speed_rmse_mps",
            "body_jerk_rms_mps3",
        ):
            assert float(r[key]) == pytest.approx(float(official[r["run"]][key]))


def test_prediction_figure_uses_the_scored_rear_axle_node():
    all_replays = rows(DATA / "replay.csv")
    sources = {(r["run_id"], r["time_s"]) for r in all_replays}
    assert len(sources) == 42 and len(all_replays) == 168
    assert all(r["status"] == "SUCCESS" for r in all_replays)
    paths = rows(DATA / "predictions.csv")
    assert len(paths) == 4 * 21
    for arm, expected_cm in (("F", -19.03), ("B", -12.48)):
        selected = [r for r in paths if r["arm"] == arm]
        start, scored = selected[0], selected[int(selected[0]["goal_node"])]
        for r, longitudinal_cm in ((start, 38.64), (scored, expected_cm)):
            dx = float(r["x_m"]) - float(r["goal_x_m"])
            dy = float(r["y_m"]) - float(r["goal_y_m"])
            yaw = float(r["goal_yaw_rad"])
            assert 100 * (dx * math.cos(yaw) + dy * math.sin(yaw)) == pytest.approx(
                longitudinal_cm, abs=0.01
            )
    for r in paths:
        if r["node"] == r["goal_node"]:
            (scored,) = [
                s
                for s in all_replays
                if (s["run_id"], s["time_s"], s["arm"])
                == (r["run"], r["sim_s"], r["arm"])
            ]
            distance = math.hypot(
                float(r["x_m"]) - float(r["goal_x_m"]),
                float(r["y_m"]) - float(r["goal_y_m"]),
            )
            assert distance == pytest.approx(
                float(scored["predicted_goal_node_position_m"])
            )
    for saved in rows(STUDY / "nmpc_ablation/tables/snapshot_replay_means.csv"):
        subset = [
            r
            for r in all_replays
            if (r["run_id"], r["arm"]) == (saved["run_id"], saved["arm"])
        ]
        assert len(subset) == int(saved["samples"])
        assert mean(float(r["objective_goal_cost"]) for r in subset) == pytest.approx(
            float(saved["objective_goal_cost"])
        )


def test_timing_panel_never_invents_an_application_percentile():
    timings = rows(DATA / "timing.csv")
    assert len(timings) == 8
    observed = [r for r in timings if r["signal"] == "proposal_gate_ms"]
    assert sorted(int(r["n"]) for r in observed) == [540, 541]
    assert all(r["p95_ms"] == "" for r in observed)
