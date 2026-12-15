"""Package selected native evidence, or rebuild the presentation data from that package."""

import argparse
import csv
import hashlib
import json
import math
from pathlib import Path
import shutil

import numpy as np

from analyze_ablation_study import metrics, read_csv
from replay_ablation_goals import (
    KinematicNMPC,
    load_config,
    load_context_config,
    replay_run,
)

ROOT = Path(__file__).resolve().parents[1]
STUDY = ROOT / "docs/studies/nmpc_ablation/tables"
REVIEW = "nmpc_ablation/20261215-independent-review"
HOST = "final_host_check/20261215T101549Z/report.json"
PAIRED = (
    "adaptive_safety_recovery/20261215T034716Z_nOjDAc/paired_summary/individual.csv"
)


def read_json(path):
    return json.loads(path.read_text())


def put_json(path, value):
    with path.open("x") as f:
        json.dump(value, f, indent=2, allow_nan=False, ensure_ascii=False)
        f.write("\n")


def put_csv(path, rows):
    with path.open("x", newline="") as f:
        writer = csv.DictWriter(
            f, list(dict.fromkeys(k for row in rows for k in row)), lineterminator="\n"
        )
        writer.writeheader()
        writer.writerows(rows)


def require_equal(value, expected, label):
    if not math.isclose(float(value), float(expected), rel_tol=1e-8, abs_tol=1e-8):
        raise ValueError(f"{label}: {value} differs from {expected}")


def pack(raw, out):
    """Save road streams and every positive-gate final FOLLOW input, with source receipts."""
    runs = read_json(raw / REVIEW / "analysis-final/report.json")["attempts"]
    index, sources = [], {}

    def record(path):
        sources[str(path.relative_to(raw))] = hashlib.sha256(
            path.read_bytes()
        ).hexdigest()

    record(raw / REVIEW / "analysis-final/report.json")
    for run in runs:
        item = {
            k: run.get(k)
            for k in (
                "run_id",
                "scenario",
                "block",
                "stage",
                "mode",
                "applied_arm",
                "status",
                "failure_stage",
                "parking_started",
                "started",
            )
        }
        index.append(item)
        if run["status"] != "SUCCESS" or run["stage"] == "prepare":
            continue
        # Archived analyses have absolute paths from the acquisition workstation.
        parts = Path(run["source"]).parts
        src = raw.joinpath(*parts[parts.index("results") + 1 :])
        dest = out / run["run_id"]
        dest.mkdir()
        if run["stage"] == "road":
            for name in ("control.csv", "context.csv"):
                record(src / name)
                shutil.copyfile(src / name, dest / name)
            continue
        for name in (
            "reference.json",
            "context.csv",
            "parking_control.csv",
            "context_horizons.jsonl",
        ):
            record(src / name)
        put_json(
            dest / "reference.json",
            {"final_goal": read_json(src / "reference.json")["final_goal"]},
        )
        controls, contexts = [], []
        with (
            (src / "context_horizons.jsonl").open() as pred,
            (dest / "context_horizons.jsonl").open("x") as target,
        ):
            for c, w, line in zip(
                read_csv(src / "parking_control.csv"),
                read_csv(src / "context.csv"),
                pred,
                strict=True,
            ):
                model = json.loads(line)
                if not (
                    float(c["sim_time"]) == float(w["sim_time"]) == model["sim_time"]
                    and c["phase"] == w["phase"] == model["phase"]
                    and int(c["segment_id"])
                    == int(w["segment_id"])
                    == model["segment_id"]
                ):
                    raise ValueError("Unbound source rows")
                if w["phase"] == "FOLLOW" and float(w["beta"]) > 0:
                    controls.append(c)
                    contexts.append(w)
                    target.write(line)
        put_csv(dest / "context.csv", contexts)
        put_csv(dest / "parking_control.csv", controls)
    put_json(out / "attempts.json", index)
    record(raw / HOST)
    timing = []
    for session in read_json(raw / HOST)["sessions"]:
        src = raw / "nmpc_active/FULL" / Path(session["full"]).name / "control.csv"
        record(src)
        for row in read_csv(src):
            if row["solve_attempted"] == "True":
                timing.append(
                    dict(
                        run=session["id"],
                        sim_s=row["sim_time"],
                        published=row["published"],
                        solve_ms=row["solve_time_ms"],
                        work_ms=row["cycle_time_ms"],
                        period_ms=row["period_ms"],
                    )
                )
    put_csv(out / "timing.csv", timing)
    put_json(
        out / "observer.json",
        [
            {k: s[k] for k in ("id", "same_stamp_receipt_ms", "road_solver")}
            for s in read_json(raw / HOST)["sessions"]
        ],
    )
    record(raw / PAIRED)
    paired = read_csv(raw / PAIRED)
    for row in paired:
        for key in ("mission", "context", "full"):
            row[key] = Path(row[key]).name
    put_csv(out / "comparison.csv", paired)
    put_json(out / "sources.sha256.json", sources)


def derive(packet, out):
    """Validate old metrics and solve four registered objectives on identical inputs."""
    cfg, fixed, _ = load_config(
        ROOT / "configs/nmpc_shadow.yaml", ROOT / "configs/carla.yaml"
    )
    _, policy = load_context_config(ROOT / "configs/context_adaptive_nmpc.yaml", fixed)
    solver = KinematicNMPC(cfg, fixed)
    registered = {r["run_id"]: r for r in read_csv(STUDY / "runs.csv")}
    index = read_json(packet / "attempts.json")
    road, profile, replay, paths = [], [], [], []
    road_keys = (
        "cte_rmse_m",
        "yaw_rmse_deg",
        "speed_rmse_mps",
        "command_jerk_rms_mps3",
        "body_jerk_rms_mps3",
        "wheel_rate_rms_radps",
        "applied_alpha_mean",
        "solver_p95_ms",
        "surveyed_cte_rmse_m",
    )
    for run in index:
        rid, stage = run["run_id"], run["stage"]
        if run["status"] != "SUCCESS" or stage == "prepare":
            continue
        src = packet / rid
        if stage == "road":
            values, series = metrics(src, True, run["mode"], {})
            for k in road_keys:
                require_equal(values[k], registered[rid][k], rid + " " + k)
            road.append(
                dict(
                    run=rid,
                    mode=run["mode"],
                    scenario=run["scenario"],
                    block=run["block"],
                    n=sum(r["valid"] for r in series),
                    **{k: values[k] for k in road_keys},
                )
            )
            if run["scenario"] == "R2" and run["mode"] == "A":
                ctx = {
                    (r["sim_time"], r["trajectory_id"]): r
                    for r in read_csv(src / "context.csv")
                }
                for r in read_csv(src / "control.csv"):
                    if r["published"] != "True":
                        continue
                    w = ctx[r["sim_time"], r["trajectory_id"]]
                    expected = policy.weights(float(w["alpha"]))
                    for k in policy.names:
                        require_equal(w["actual_" + k], getattr(expected, k), k)
                    profile.append(
                        dict(
                            run=rid,
                            time_s=r["sim_time"],
                            preview_curvature=w["preview_curvature"],
                            curvature_demand=w["curvature_demand"],
                            speed_demand=w["speed_change_demand"],
                            alpha=w["alpha"],
                            **{k: w["actual_" + k] for k in policy.names},
                        )
                    )
        else:
            # Preselected example: first maximum gate in the sole actual P1/A trace.
            rows = read_csv(src / "context.csv")
            example = (
                float(max(rows, key=lambda r: float(r["beta"]))["sim_time"])
                if stage == "mission"
                else None
            )

            def save_path(t, arm, beta, node, goal, ref, result):
                if t != example:
                    return
                for i, (state, reference) in enumerate(
                    zip(result.predicted_states, ref, strict=True)
                ):
                    paths.append(
                        dict(
                            run=rid,
                            sim_s=t,
                            arm=arm,
                            beta=beta,
                            node=i,
                            goal_node=node,
                            x_m=state[0],
                            y_m=state[1],
                            ref_x_m=reference[0],
                            ref_y_m=reference[1],
                            goal_x_m=goal.x,
                            goal_y_m=goal.y,
                            goal_yaw_rad=goal.yaw,
                        )
                    )

            replay.extend(
                replay_run(
                    dict(run, source=str(src)), solver, policy, on_solution=save_path
                )
            )
    for archived in read_csv(STUDY / "snapshot_replay_means.csv"):
        rows = [
            r
            for r in replay
            if (r["run_id"], r["arm"]) == (archived["run_id"], archived["arm"])
        ]
        if len(rows) != int(archived["samples"]) or sum(
            r["status"] == "SUCCESS" for r in rows
        ) != int(archived["success"]):
            raise ValueError("Replay counts differ")
        for key in (
            "predicted_goal_node_position_m",
            "predicted_goal_node_abs_yaw_deg",
            "accel_mps2",
            "steer_rad",
            "objective_goal_cost",
        ):
            require_equal(np.mean([r[key] for r in rows]), archived[key], key)
    for name, data in (
        ("road", road),
        ("alpha", profile),
        ("replay", replay),
        ("predictions", paths),
    ):
        put_csv(out / (name + ".csv"), data)
    stats = []
    for session in read_json(packet / "observer.json"):
        rows = [r for r in read_csv(packet / "timing.csv") if r["run"] == session["id"]]
        for key in ("solve_ms", "work_ms", "period_ms"):
            x = [float(r[key]) for r in rows if r[key]]
            stats.append(
                dict(
                    run=session["id"],
                    signal=key,
                    n=len(x),
                    median_ms=np.median(x),
                    max_ms=max(x),
                    p95_ms=np.percentile(x, 95),
                )
            )
            if key == "solve_ms":
                require_equal(stats[-1]["p95_ms"], session["road_solver"]["p95"], key)
        receipt = session["same_stamp_receipt_ms"]["proposal_gate"]["observed"]
        stats.append(
            dict(
                run=session["id"],
                signal="proposal_gate_ms",
                n=receipt["n"],
                median_ms=receipt["median"],
                max_ms=receipt["max"],
                p95_ms="",
            )
        )
    put_csv(out / "timing.csv", stats)
    shutil.copyfile(packet / "comparison.csv", out / "comparison.csv")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("operation", choices=("pack", "derive"))
    parser.add_argument("source", type=Path)
    parser.add_argument("new_output", type=Path)
    args = parser.parse_args()
    args.new_output.mkdir(parents=True, exist_ok=False)
    (pack if args.operation == "pack" else derive)(args.source, args.new_output)
