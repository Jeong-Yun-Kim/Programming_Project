"""Identical native inputs, four factorial objectives and immutable study inputs."""

from dataclasses import replace
import json
import math
from pathlib import Path
import sys

import pytest

ROOT = Path(__file__).resolve().parents[1]
sys.path[:0] = [
    str(ROOT / "experiments/nmpc_ablation"),
    str(ROOT / "scripts"),
    str(ROOT / "ros2_ws/src/project_support"),
]
from build_study import build
from policy import goal_cost, StudyContext
from project_support.nmpc.config import load_config
from project_support.nmpc.reference import reference_horizon
from project_support.nmpc.solver import KinematicNMPC
from project_support.reference_adapters import parking_reference
from project_support.reference_trajectory import FinalGoal, ReferenceTrajectory


@pytest.mark.parametrize("case", ["road", "cusp", "goal"])
def test_applied_objectives(tmp_path, case):
    config, weights, _ = load_config(
        ROOT / "configs/nmpc_shadow.yaml", ROOT / "configs/carla.yaml"
    )
    solver = KinematicNMPC(config, weights)
    ref = parking_reference(
        [[0, 0, 0, 1], [3, 0, 0, 1], [0, 0, 0, -1]],
        trajectory_id="bay",
        final_goal=FinalGoal("slot", 0, 0, 0),
        dt=None,
    )
    if case == "road":
        ref = ReferenceTrajectory(
            "road",
            "road",
            "map",
            tuple(replace(p, is_final_goal=False) for p in ref.segments[0]),
        )
    s = 1 if case == "goal" else 0
    x = 0.25 if s else 2.9
    projection = ref.project(x, 0, frame_id="map", segment_id=s)
    horizon = reference_horizon(ref, projection, config)
    inputs = {}
    for arm in ("F", "A", "B", "AB"):
        folder = tmp_path / arm
        folder.mkdir()
        runtime = StudyContext(ROOT, folder, solver, "adaptive", False, arm)
        try:
            inputs[arm] = runtime.prepare(ref, projection, horizon, 12.0)
            assert runtime.provider.fixed.values() == pytest.approx(
                runtime.provider.weights(0.5).values()
            )
            state = [x, 0.01, 0.02, 0.0]
            solver.reset("independent")
            result = solver.solve(
                state, horizon, (0.0, 0.0), timestamp=12.0, **inputs[arm]
            )
            assert result.success
            term = inputs[arm]["goal_precision"]
            contribution = goal_cost(term, result.predicted_states)
            from project_support.nmpc.model import tracking_errors

            w = inputs[arm]["weights"]
            base = 0.0
            previous = (0.0, 0.0)
            for i, u in enumerate(result.predicted_controls):
                state_i = result.predicted_states[i]
                e = tracking_errors(state_i, horizon.states[i])
                delta = (u - previous) / config.dt
                ay = state_i[3] ** 2 * math.tan(u[1]) / config.wheelbase
                base += (
                    w.q_y * e.lateral**2
                    + w.q_psi * e.yaw**2
                    + w.q_v * e.velocity**2
                    + w.q_a * u[0] ** 2
                    + w.r_delta * u[1] ** 2
                    + w.q_jerk * delta[0] ** 2
                    + w.q_steer_rate * delta[1] ** 2
                    + w.q_lateral_accel * ay**2
                )
                previous = u
            e = tracking_errors(result.predicted_states[-1], horizon.states[-1])
            base += (
                w.terminal_y * e.lateral**2
                + w.terminal_psi * e.yaw**2
                + w.terminal_v * e.velocity**2
            )
            assert result.objective_value == pytest.approx(
                base + contribution, rel=1e-8
            )
            if case == "goal" and arm in ("B", "AB"):
                assert contribution > 0
                values = term.parameters(horizon, config.N + 1)
                assert sum(values[7:]) == pytest.approx(term.beta)
                assert 0 < term.beta <= 1
            else:
                assert term is None and contribution == 0
        finally:
            runtime.close()
    assert inputs["F"]["weights"] == inputs["B"]["weights"] == weights
    assert inputs["A"]["weights"] == inputs["AB"]["weights"]
    assert inputs["A"]["weights"] != weights
    assert inputs["B"]["goal_precision"] == inputs["AB"]["goal_precision"]


def test_private_checkout_gates_and_source(tmp_path):
    trees = [build(tmp_path / m, "P1", m) for m in ("F", "A")]
    for tree in trees:
        for name in (
            "run_nmpc_active.py",
            "run_nmpc_active.sh",
            "nmpc_parking_validation.py",
            "nmpc_source_identity.py",
            "final_demo.sh",
        ):
            assert (tree / "scripts" / name).read_bytes() == (
                ROOT / "scripts" / name
            ).read_bytes()
        assert not (tree / "results").exists()
        for name in json.loads((tree / "study.json").read_text())["sha256"]:
            file = tree / "scripts" / name
            if file.suffix == ".py" and file.exists():
                compile(file.read_text(), str(file), "exec")
        assert (
            "Adaptive parking weights are admitted only in the integrated"
            in (tree / "scripts/run_parking.py").read_text()
        )
    assert (trees[0] / "scripts/nmpc_parking_runtime.py").read_bytes() == (
        trees[1] / "scripts/nmpc_parking_runtime.py"
    ).read_bytes()
    assert (trees[0] / "scripts/run_context_adaptive_nmpc.py").read_bytes() != (
        trees[1] / "scripts/run_context_adaptive_nmpc.py"
    ).read_bytes()


def test_cost_wraps_at_selected_rear_axle_node():
    import math
    from project_support.nmpc.goal import GoalPrecision
    from types import SimpleNamespace

    goal = SimpleNamespace(x=1, y=3, yaw=math.pi - 0.01, target_speed=0)
    term = GoalPrecision(goal, "ref", 3, 1, 0.4, 16, 12, 8)
    prediction = [[99, 99, 0, 99], [2, 5, -math.pi + 0.01, -0.2], [49, 9, 0, 9]]
    assert goal_cost(term, prediction) == pytest.approx(
        0.4 * (16 * 5 + 12 * 0.02**2 + 8 * 0.2**2)
    )
    assert goal_cost(None, prediction) == 0


def test_single_pair_has_no_sample_sd_and_failed_arm_is_counted():
    from analyze_ablation_study import summarize_runs

    rows = []
    for block, arm, status, cte in [
        (1, "F", "SUCCESS", 0.2),
        (1, "A", "SUCCESS", 0.1),
        (2, "F", "SUCCESS", 0.3),
        (2, "A", "FAILED", 0.02),
    ]:
        rows.append(
            dict(
                scenario="R1",
                mode=arm,
                block=block,
                run_id=f"{block}-{arm}",
                stage="road",
                status=status,
                exposure_ok=True,
                metrics={"cte": cte},
            )
        )
    stats, effects = summarize_runs(rows)
    assert stats["R1/A"]["attempted"] == 2 and stats["R1/A"]["success"] == 1
    assert stats["R1/F"]["metrics"]["cte"]["sd"] == pytest.approx(0.1 / 2**0.5)
    assert effects[0]["metrics"]["cte"]["mean"] == pytest.approx(-0.1)
    assert (
        effects[0]["metrics"]["cte"]["sd"] is None and len(effects[0]["excluded"]) == 1
    )


def test_study_server_loads_town05_and_preserves_native_arguments(monkeypatch):
    from run_ablation_parking import ParkingStudySession, Session

    calls = []
    monkeypatch.setattr(Session, "launch", lambda self, name, args: calls.append((name, args)))
    session = object.__new__(ParkingStudySession)
    session.data = {}
    server = ["binary", "CarlaUE4", "-quality-level=Epic", "-ResX=960", "-ResY=540"]
    session.launch("server", server)
    session.launch("mission", ["native", "mission"])
    assert calls == [
        ("server", server[:2] + ["/Game/Carla/Maps/Town05"] + server[2:]),
        ("mission", ["native", "mission"]),
    ]
    assert session.data["server_argv"] == calls[0][1]
