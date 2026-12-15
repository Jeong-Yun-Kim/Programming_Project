"""Re-solve positive-gate FOLLOW snapshots without a simulator or command publisher."""

import argparse
import csv
from dataclasses import asdict, replace
import json
import math
from pathlib import Path
from statistics import mean
import sys

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(ROOT / "ros2_ws/src/project_support"), str(ROOT / "experiments/nmpc_ablation")]
from policy import goal_cost
from project_support.nmpc.config import load_config
from project_support.nmpc.context import load_context_config
from project_support.nmpc.data import ReferenceHorizon
from project_support.nmpc.goal import GoalPrecision
from project_support.nmpc.solver import KinematicNMPC
from project_support.reference_trajectory import FinalGoal, ReferencePoint, with_curvature


def replay_run(run, solver, weights, *, on_solution=None):
    folder = Path(run["source"])
    goal = FinalGoal(**json.loads((folder / "reference.json").read_text())["final_goal"])
    rows = []
    with (folder / "parking_control.csv").open() as ctr, (folder / "context.csv").open() as ctx, (
        folder / "context_horizons.jsonl"
    ).open() as predictions:
        for control, context, line in zip(csv.DictReader(ctr), csv.DictReader(ctx), predictions, strict=True):
            pred = json.loads(line)
            t = float(control["sim_time"])
            if not (t == float(context["sim_time"]) == pred["sim_time"] and
                    control["phase"] == context["phase"] == pred["phase"] and
                    int(control["segment_id"]) == int(context["segment_id"]) == pred["segment_id"]):
                raise ValueError("Frame join mismatch")
            beta = float(context["beta"])
            if control["phase"] != "FOLLOW" or beta <= 0:
                continue
            if not all(context[k] == "True" for k in (
                "final_goal_valid", "final_segment", "goal_in_horizon", "trajectory_match"
            )):
                raise ValueError("Positive native gate without FinalGoal")
            states = np.array(pred["model_reference"])
            points = tuple(ReferencePoint(**v) for v in pred["reference"])
            node = int(context["goal_node"])
            if math.dist((goal.x, goal.y), (points[node].x, points[node].y)) > 1e-6:
                raise ValueError("Recorded goal node does not match final goal")
            model_points = with_curvature([
                replace(p, x=s[0], y=s[1], yaw=s[2], v_ref=s[3])
                for p, s in zip(points, states, strict=True)
            ])
            horizon = ReferenceHorizon(
                pred["trajectory_id"] + "/model_point=rear_axle", pred["segment_id"], states, model_points
            )
            offset = float(control["rear_offset_m"])
            model_goal = replace(goal, x=goal.x-offset*math.cos(goal.yaw), y=goal.y-offset*math.sin(goal.yaw))
            term = GoalPrecision(model_goal, horizon.trajectory_id, horizon.segment_id, node, beta,
                                 *[weights.goal_weights[k] for k in ("position", "yaw", "velocity")])
            if pred.get("candidate_model_goal") and pred["candidate_model_goal"] != asdict(term):
                raise ValueError("Replay goal differs from the recorded candidate")
            state = [float(control[k]) for k in ("model_x", "model_y", "yaw", "v")]
            previous = [float(context[k]) for k in ("previous_a", "previous_delta")]
            alpha = float(context["alpha"])
            for arm in ("F", "A", "B", "AB"):
                solver.reset("INDEPENDENT_REPLAY")
                cost = term if arm in ("B", "AB") else None
                stage = weights.weights(alpha) if arm in ("A", "AB") else weights.fixed
                sol = solver.solve(state, horizon, previous, timestamp=t, weights=stage, goal_precision=cost)
                row = dict(run_id=run["run_id"], scenario=run["scenario"], source_stage=run["stage"],
                           applied_live_arm=run["applied_arm"], time_s=t, arm=arm, status=sol.status,
                           alpha=alpha, gate_beta=beta, cost_beta=beta if cost else 0.0)
                if sol.success:
                    x, y, psi, speed = sol.predicted_states[node]
                    if on_solution is not None:
                        on_solution(t, arm, beta, node, model_goal, states, sol)
                    row.update(
                        remaining_path_m=float(context["distance_to_final_goal"]),
                        actor_goal_distance_m=float(control["distance_to_final_goal"]),
                        predicted_goal_node_speed_error_mps=speed-model_goal.target_speed,
                        accel_mps2=sol.first_acceleration, steer_rad=sol.first_steering,
                        predicted_goal_node_position_m=math.hypot(x-model_goal.x, y-model_goal.y),
                        predicted_goal_node_abs_yaw_deg=abs(math.degrees(math.remainder(psi-goal.yaw, 2*math.pi))),
                        objective_goal_cost=goal_cost(cost, sol.predicted_states),
                    )
                    if arm == run["applied_arm"]:
                        row["live_accel_residual_mps2"] = sol.first_acceleration - float(control["nmpc_a"])
                        row["live_steer_residual_rad"] = sol.first_steering - float(control["nmpc_delta"])
                    if run["stage"] == "shadow" and arm == run["mode"]:
                        row["candidate_accel_residual_mps2"] = sol.first_acceleration - float(context["evaluated_a"])
                        row["candidate_steer_residual_rad"] = sol.first_steering - float(context["evaluated_delta"])
                        row["candidate_goal_cost_residual"] = row["objective_goal_cost"] - float(context["candidate_goal_cost"])
                rows.append(row)
    return rows


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("analysis", type=Path)
    parser.add_argument("output", type=Path)
    args = parser.parse_args()
    args.output.mkdir(parents=True, exist_ok=False)
    runs = json.loads((args.analysis / "report.json").read_text())["attempts"]
    config, fixed, _ = load_config(ROOT / "configs/nmpc_shadow.yaml", ROOT / "configs/carla.yaml")
    _, weights = load_context_config(ROOT / "configs/context_adaptive_nmpc.yaml")
    solver = KinematicNMPC(config, fixed)
    rows, summary = [], []
    for run in runs:
        if run["stage"] not in ("shadow", "mission") or run["status"] != "SUCCESS":
            continue
        data = replay_run(run, solver, weights)
        rows.extend(data)
        for arm in ("F", "A", "B", "AB"):
            selected = [r for r in data if r["arm"] == arm]
            ok = [r for r in selected if r["status"] == "SUCCESS"]
            residuals = {k for r in ok for k in r if "_residual" in k}
            summary.append(dict(run_id=run["run_id"], source_stage=run["stage"], arm=arm,
                                **{"max_abs_" + k: max(abs(r[k]) for r in ok) for k in sorted(residuals)},
                                samples=len(selected), success=len(ok), **{
                                    k: mean(r[k] for r in ok) if ok else None for k in
                                    ("predicted_goal_node_position_m", "predicted_goal_node_abs_yaw_deg",
                                     "accel_mps2", "steer_rad", "objective_goal_cost")
                                }))
    for name, records in (("snapshots", rows), ("run_means", summary)):
        fields = list(dict.fromkeys(k for r in records for k in r))
        with (args.output / (name + ".csv")).open("x", newline="") as f:
            writer = csv.DictWriter(f, fields)
            writer.writeheader()
            writer.writerows(records)


if __name__ == "__main__":
    main()
