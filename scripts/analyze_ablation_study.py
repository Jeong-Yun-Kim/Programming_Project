"""Summarize closed-loop runs by arm, scenario and matched block; preserve partial traces."""

import argparse
from collections import defaultdict
import csv
import json
import math
from pathlib import Path
from statistics import mean, stdev
import sys

import numpy as np
import yaml

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "ros2_ws/src/project_support"))
from comparison_metrics import distribution, summarize, valid_intervals

GAP = 0.200001


def read_csv(path):
    with path.open() as stream:
        return list(csv.DictReader(stream))


def num(row, key):
    raw = row.get(key)
    if raw in (None, ""):
        return None
    x = float(raw)
    if not math.isfinite(x):
        raise ValueError("Nonfinite measurement " + key)
    return x


def actual_weights(rows, mode, road):
    from project_support.nmpc.context import load_context_config

    _, p = load_context_config(ROOT / "configs/context_adaptive_nmpc.yaml")
    for r in rows:
        alpha = num(r, "alpha") if mode in ("A", "AB") else 0.5
        expected = p.weights(alpha)
        beta = 0 if road or mode not in ("B", "AB") else num(r, "beta")
        if (
            any(
                abs(float(r["actual_" + k]) - getattr(expected, k)) > 1e-10
                for k in p.names
            )
            or num(r, "actual_beta") != beta
        ):
            raise ValueError("Actual objective differs from registered arm")
        if road and num(r, "beta") != 0:
            raise ValueError("Road advertised a positive goal gate")
        if road:
            continue
        cost = num(r, "actual_goal_cost")
        if (
            r["study_actual_arm"] != mode
            or num(r, "actual_alpha") != alpha
            or (
                beta
                and (r["final_segment"] != "True" or r["goal_in_horizon"] != "True")
            )
            or (cost is None and r["actual_solver_status"] == "SUCCESS")
            or (cost is not None and (cost < 0 or (beta == 0 and cost != 0)))
        ):
            raise ValueError("Invalid parking objective receipt")


def stats(metrics):
    vals = [x for x in metrics if x is not None]
    return dict(
        n=len(vals),
        mean=mean(vals) if vals else None,
        sd=stdev(vals) if len(vals) > 1 else None,
        min=min(vals, default=None),
        max=max(vals, default=None),
    )


def weighted(rows, key):
    terms = [
        (dt, (a[key] + b[key]) / 2)
        for dt, a, b in valid_intervals(rows, GAP)
        if a.get(key) is not None and b.get(key) is not None
    ]
    return sum(t * v for t, v in terms) / sum(t for t, _ in terms) if terms else None


def trace(folder, road, mode):
    ctrl = read_csv(folder / ("control.csv" if road else "parking_control.csv"))
    ctx = read_csv(folder / "context.csv")
    actual_weights(ctx, mode, road)
    if road:
        relevant = [r for r in ctrl if r["solve_attempted"] == "True"]
    else:
        relevant = ctrl
    # Never attach a later cycle's policy by nearest wall time.
    joined = {(r["sim_time"], r["trajectory_id"]): r for r in ctx} if road else None
    if road and (
        len(joined) != len(ctx)
        or any(
            (r["sim_time"], r["trajectory_id"]) not in joined
            for r in relevant
            if r["published"] == "True"
        )
    ):
        raise ValueError("Missing or ambiguous road context for a published command")
    if not road and (
        len(ctrl) != len(ctx)
        or any(
            (a["sim_time"], a["phase"], a["segment_id"])
            != (b["sim_time"], b["phase"], b["segment_id"])
            for a, b in zip(ctrl, ctx)
        )
    ):
        raise ValueError("Unbound parking context")
    samples = []
    for i, r in enumerate(relevant):
        c = joined.get((r["sim_time"], r["trajectory_id"])) if road else ctx[i]
        t = float(r["sim_time"])
        sid = int(r["segment_id"] or 0)
        good = (
            r["published"] == "True" if road else r["phase"] == "FOLLOW"
        ) and c is not None
        s = dict(
            time_s=t, segment=sid, valid=good, reason=None if good else "outside_phase"
        )
        if not road:
            s["phase"] = r["phase"]
        if c is not None:
            s["solver_status"] = c["actual_solver_status"]
            if s["solver_status"] != "SUCCESS":
                s.update(valid=False, reason="failed_solve")
        if s["valid"]:
            yaw = num(r, "e_psi")
            s.update(
                cte=num(r, "e_y"),
                speed_error=num(r, "e_v"),
                yaw2=yaw * yaw,
                yaw_error_rad=yaw,
                signed_v=num(r, "v"),
                reference_v=num(r, "reference_v"),
                a=num(r, "a_measured" if road else "applied_a"),
                wheel=num(r, "delta_measured" if road else "applied_delta"),
                k=abs(num(c, "reference_curvature")),
                alpha=num(c, "alpha"),
                preview_curvature=num(c, "preview_curvature"),
                curvature_demand=num(c, "curvature_demand"),
                speed_change_demand=num(c, "speed_change_demand"),
                actual_alpha=num(c, "alpha") if mode in ("A", "AB") else 0.5,
                beta=num(c, "actual_beta"),
                candidate_beta=num(c, "candidate_beta") if not road else None,
                candidate_goal_cost=num(c, "candidate_goal_cost") if not road else None,
                cost=0.0 if road else num(c, "actual_goal_cost"),
                goal_distance=num(r, "distance_to_final_goal"),
                solve_ms=num(c, "actual_solver_time_ms"),
                command_a=num(r, "command_acceleration" if road else "nmpc_a"),
            )
            if road:
                s.update(route_s=num(r, "route_s"), route_cte=num(r, "route_cte"),
                         signal_phase=r["signal_phase"])
        samples.append(s)
    return samples, ctx


def metrics(folder, road, mode, report):
    samples, ctx = trace(folder, road, mode)
    valid = [s for s in samples if s["valid"]]
    solver_counts = dict(solver_attempts=len(ctx),
                         solver_successes=sum(c["actual_solver_status"] == "SUCCESS" for c in ctx))
    if not valid:
        return (solver_counts if ctx else {}), samples
    info = summarize(samples, GAP)
    d = {
        k: info[k]
        for k in (
            "cte_rmse_m",
            "cte_p95_m",
            "cte_max_m",
            "speed_rmse_mps",
            "body_accel_rms_mps2",
            "body_jerk_rms_mps3",
            "wheel_rate_rms_radps",
            "valid_time_s",
            "time_coverage",
        )
    }
    yaw2 = weighted(samples, "yaw2")
    periods = valid_intervals(samples, GAP)
    exposure = [s for s in valid if s["beta"] > 0]
    times = distribution([t for r in ctx if (t := num(r, "actual_solver_time_ms")) is not None])
    curvature = distribution([s["k"] for s in valid])
    curve_samples = [
        dict(s, valid=s["valid"] and s["k"] >= 0.02) if s["valid"] else s
        for s in samples
    ]
    curve_info = summarize(curve_samples, GAP)
    d.update(
        curvature_p50_inv_m=curvature["p50"],
        curvature_p99_inv_m=curvature["p99"],
        turning_valid_s=curve_info["valid_time_s"],
        turning_cte_rmse_m=curve_info["cte_rmse_m"],
        command_jerk_rms_mps3=math.sqrt(
            sum((b["command_a"] - a["command_a"]) ** 2 / dt for dt, a, b in periods)
            / sum(dt for dt, _, _ in periods)
        )
        if periods
        else None,
    )
    d.update(
        yaw_rmse_deg=math.degrees(math.sqrt(yaw2)) if yaw2 is not None else None,
        elapsed_window_s=valid[-1]["time_s"] - valid[0]["time_s"],
        scheduled_alpha_mean=weighted(samples, "alpha"),
        applied_alpha_mean=weighted(samples, "actual_alpha"),
        applied_alpha_max=max(r["actual_alpha"] for r in valid),
        scheduled_alpha_max=max(r["alpha"] for r in valid),
        scheduled_alpha_min=min(r["alpha"] for r in valid),
        scheduled_alpha_total_variation=sum(
            abs(a["alpha"] - b["alpha"]) for _, a, b in periods
        ),
        curvature_p95_inv_m=distribution([s["k"] for s in valid])["p95"],
        curvature_max_inv_m=max(s["k"] for s in valid),
        speed_mean_mps=weighted(samples, "signed_v"),
        reference_speed_mean_mps=weighted(samples, "reference_v"),
        beta_first_since_start_s=exposure[0]["time_s"] - valid[0]["time_s"]
        if exposure
        else None,
        beta_first_distance_m=exposure[0]["goal_distance"] if exposure else None,
        beta_active_samples=len(exposure),
        beta_active_time_s=sum(
            dt * ((a["beta"] > 0) + (b["beta"] > 0)) / 2 for dt, a, b in periods
        ),
        goal_cost_peak=max(s["cost"] for s in valid),
        goal_cost_time_integral=sum(
            dt * (a["cost"] + b["cost"]) * 0.5 for dt, a, b in periods
        ),
        solver_p95_ms=times["p95"],
        solver_max_ms=times["max"],
        **solver_counts,
    )
    if road:
        route = [dict(s, cte=s.get("route_cte"), valid=s["valid"] and s.get("route_cte") is not None)
                 for s in samples]
        d["surveyed_cte_rmse_m"] = summarize(route, GAP)["cte_rmse_m"]
        after_20 = [dict(s, valid=s["valid"] and s.get("route_s") is not None and 20 < s["route_s"] <= 85)
                    for s in samples]
        d["after_20m_internal_cte_rmse_m"] = summarize(after_20, GAP)["cte_rmse_m"]
        d["red_sample_fraction"] = sum(s["signal_phase"] == "Red" for s in valid) / len(valid)
    if not road:
        tel = read_csv(folder / "telemetry.csv")
        hold = next((r for r in tel if r["phase"] == "PARKED_HOLD"), None)
        near = [
            dict(
                time_s=float(r["time_s"]),
                segment=int(r["segment"]),
                valid=(
                    int(r["segment"]) == 3
                    and r["phase"] == "FOLLOW"
                    and float(r["goal_error_m"]) <= 0.6
                ),
                distance=float(r["goal_error_m"]),
                abs_yaw=abs(float(r["yaw_error_deg"])),
                abs_v=abs(float(r["signed_speed_mps"])),
            )
            for r in tel
        ]
        parked = report.get("state") == "PARKED" and report.get("PARKING_DRIVE") == "SUCCESS"
        d.update(
            final_position_m=report.get("PARKING_FINAL_POSITION_ERROR") if parked else None,
            final_yaw_deg=report.get("PARKING_FINAL_YAW_ERROR") if parked else None,
            final_speed_mps=report.get("final_speed_mps") if parked else None,
            hold_distance_m=num(hold or {}, "goal_error_m"),
            hold_yaw_deg=num(hold or {}, "yaw_error_deg"),
            near_mean_position_m=weighted(near, "distance"),
            near_mean_abs_yaw_deg=weighted(near, "abs_yaw"),
            near_mean_abs_speed_mps=weighted(near, "abs_v"),
            shift_count=len(report.get("GEAR_CHANGES", [])),
            minimum_clearance_m=report.get("minimum_clearance_m"),
        )
    return d, samples


def paths_from_log(path, prefix):
    return (
        [
            Path(line[len(prefix) :])
            for line in path.read_text(errors="replace").splitlines()
            if line.startswith(prefix)
        ]
        if path.is_file()
        else []
    )


def load_attempt(path):
    rec = json.loads(path.read_text())
    stage = rec.get("stage", "road")
    road = stage == "road"
    outcome = dict(
        run_id=path.parent.name,
        stage=stage,
        block=rec["block"],
        mode=rec["mode"],
        scenario=rec["scenario"],
        status=rec["state"],
        server_profile=[v for v in rec.get("server_argv", []) if not v.startswith("-abslog=")],
        parking_started=False if stage in ("mission", "shadow") and not rec["mission_started"] else None,
        failure_stage=("setup" if not rec["mission_started"] else "unknown") if rec["state"] == "FAILED" else None,
        run_path=str(path.parent),
        started=rec["mission_started"],
        error=rec.get("native_reason") or rec.get("error"),
        failure_details=rec.get("failure_details", []),
        first_failure=next(iter(rec.get("failure_details", [])), None),
        cleanup_ok=rec.get("cleanup_ok"),
        stack_crashes=rec.get("stack_crashes", []),
        metrics={},
        exposure_ok=False,
    )
    mission = Path(rec["mission"]) if rec.get("mission") else None
    if road and rec.get("full"):
        folder = Path(rec["full"])
        report = yaml.safe_load((folder / "validation.yaml").read_text())
        if report.get("status") == "FAILED":
            nmpc = report.get("nmpc", {})
            outcome["first_failure"] = report.get("error") or nmpc.get("failure")
            for dirname in report.get("main_directories", []):
                for run in Path(dirname).glob("signal/baseline/*/*/run_*.json"):
                    info = json.loads(run.read_text())
                    if info.get("status") == "failed" and not outcome["first_failure"]:
                        outcome["first_failure"] = info.get("reason")
            outcome["movement_publications"] = nmpc.get("publications")
            outcome["failure_stage"] = "road_before_control" if nmpc.get("publications") == 0 else "road"
        outcome.update(
            collisions=len(report["collisions"]) if "collisions" in report else None,
            safe_stop=report.get("safe_stop"),
            native_status=report["status"],
        )
    elif (
        stage in ("mission", "shadow")
        and mission
        and list((mission / "parking").glob("*/result.yaml"))
    ):
        (reportfile,) = (mission / "parking").glob("*/result.yaml")
        folder = reportfile.parent
        report = yaml.safe_load(reportfile.read_text())
        outcome.update(
            collisions=report.get("collision_count"),
            start=report.get("actual_start_pose"),
            directions=report.get("directions"),
            native_status=report.get("state"),
            handoff=report.get("handoff"),
            acquisition=report.get("parking_acquisition"),
        )
        if report.get("parking_lease_fault"):
            outcome["first_failure"] = report.get("error") or report["parking_lease_fault"]
        outcome["source"] = str(folder)
        if report.get("parking_acquisition") is None and not (folder / "parking_control.csv").exists() and outcome["status"] == "FAILED":
            outcome.update(parking_started=False, failure_stage="before_parking")
            return outcome, []
        if report.get("PARKING_PATH") == "FAILED" and report.get("parking_acquisition") and outcome["status"] == "FAILED":
            outcome.update(parking_started=False, failure_stage="parking_path",
                           first_failure=report.get("error") or "Parking path failed")
            return outcome, []
    else:
        if rec.get("context"):
            context = Path(rec["context"])
            full_names = paths_from_log(context / "full.log", "ACTIVE EVIDENCE ")
            if len(full_names) == 1 and (full_names[0] / "validation.yaml").is_file():
                vr = yaml.safe_load((full_names[0] / "validation.yaml").read_text())
                outcome["first_failure"] = vr.get("error") or vr.get("nmpc", {}).get(
                    "failure"
                )
                outcome.update(
                    source=str(full_names[0]),
                    native_status=vr.get("status"),
                    safe_stop=vr.get("safe_stop"),
                    collisions=len(vr["collisions"]) if "collisions" in vr else None,
                )
        if outcome["status"] == "FAILED" and not outcome.get("first_failure"):
            outcome["first_failure"] = next(iter(outcome["failure_details"]), None)
        return outcome, []
    if stage in ("mission", "shadow") and rec.get("context"):
        auditfile = Path(rec["context"]) / "strict_audit/acceptance.yaml"
        if auditfile.exists():
            audit = yaml.safe_load(auditfile.read_text())
            outcome["strict_checks"] = audit.get("checks")
            outcome["strict_handoff"] = audit.get("strict_handoff")
    outcome["source"] = str(folder)
    try:
        applied = "F" if stage == "shadow" else rec["mode"]
        d, series = metrics(folder, road, applied, report)
        outcome["applied_arm"] = applied
        if not road:
            outcome["parking_started"] = any(s["phase"] == "FOLLOW" for s in series)
            if outcome["status"] == "FAILED":
                outcome["failure_stage"] = "parking_control" if outcome["parking_started"] else "parking_initialization"
        if stage == "shadow" and d:
            follow = [r for r in read_csv(folder / "context.csv") if r["phase"] == "FOLLOW"]
            if any(r["study_arm"] != rec["mode"] for r in follow):
                raise ValueError("Shadow candidate differs from the registered arm")
            exposed = [r for r in follow if num(r, "candidate_beta") > 0]
            outcome["shadow_candidate"] = {
                "arm": rec["mode"],
                "follow_samples": len(follow),
                "positive_beta_samples": len(exposed),
                "peak_beta": max((num(r, "candidate_beta") for r in follow), default=None),
                "peak_predicted_goal_cost": max((v for r in follow if (v := num(r, "candidate_goal_cost")) is not None), default=None),
            }
    except (OSError, KeyError, ValueError, TypeError) as e:
        outcome["analysis_error"] = str(e)
        return outcome, []
    outcome.update(
        metrics=d,
        exposure_ok=outcome["status"] == "SUCCESS" and stage != "shadow" and bool(d.get("valid_time_s"))
        and (road or rec["mode"] not in ("B", "AB") or d["beta_active_samples"] > 0),
    )
    return outcome, series


def compatible(left, right):
    if left.get("server_profile") != right.get("server_profile"):
        return False
    if left["scenario"].startswith("R"):
        return True

    def geometry(run):
        ref = json.loads((Path(run["source"]) / "reference.json").read_text())
        return ref["final_goal"], ref["points"]

    (ga, pa), (gb, pb) = geometry(left), geometry(right)
    if (
        ga != gb
        or left["directions"] != right["directions"]
        or left["directions"] != [1, -1, 1, -1]
    ):
        return False
    for seg in range(4):
        profiles = []
        for points in (pa, pb):
            v = np.array(
                [
                    [p[k] for k in ("x", "y", "yaw", "v_ref")]
                    for p in points
                    if p["segment_id"] == seg
                ]
            )
            dist = np.r_[
                0, np.cumsum(np.linalg.norm(np.diff(v[:, :2], axis=0), axis=1))
            ]
            if not len(v) or dist[-1] <= 0:
                return False
            v[:, 2] = np.unwrap(v[:, 2])
            profiles.append(
                (
                    dist[-1],
                    np.stack(
                        [
                            np.interp(np.linspace(0, dist[-1], 201), dist, col)
                            for col in v.T
                        ]
                    ),
                )
            )
        (la, a), (lb, b) = profiles
        delta = a - b
        if (
            abs(la - lb) > 0.02
            or np.hypot(*delta[:2]).max() > 0.02
            or np.abs(np.arctan2(np.sin(delta[2]), np.cos(delta[2]))).max()
            > math.radians(1)
            or np.abs(delta[3]).max() > 0.05
        ):
            return False
    return True


def summarize_runs(runs):
    by = defaultdict(list)
    for r in runs:
        if r["stage"] in ("mission", "road"):
            by[r["scenario"], r["mode"]].append(r)
    summary = {}
    effects = []
    for (sc, mode), group in sorted(by.items()):
        finished = [r for r in group if r["status"] == "SUCCESS" and r["metrics"]]
        summary[f"{sc}/{mode}"] = dict(
            attempted=len(group),
            success=sum(r["status"] == "SUCCESS" for r in group),
            completed_metrics=len(finished),
            run_ids=[r["run_id"] for r in group],
            metrics={
                k: stats([r["metrics"].get(k) for r in finished])
                for k in sorted({k for r in finished for k in r["metrics"]})
            },
        )
    for sc in sorted({key[0] for key in by}):
        for label, arms, coeff in [
            ("A-F", "AF", (1, -1)),
            ("AB-B", ["AB", "B"], (1, -1)),
            ("B-F", "BF", (1, -1)),
            ("AB-A", ["AB", "A"], (1, -1)),
            ("interaction", ["AB", "A", "B", "F"], (1, -1, -1, 1)),
        ]:
            if sc.startswith("R") and label != "A-F":
                continue
            values = defaultdict(list)
            pairs = []
            excluded = []
            for block in sorted({r["block"] for r in runs if r["scenario"] == sc}):
                matched = [
                    [
                        r
                        for r in by[sc, a]
                        if r["block"] == block
                        and r["status"] == "SUCCESS"
                        and r["exposure_ok"]
                    ]
                    for a in arms
                ]
                if not all(len(g) == 1 for g in matched):
                    excluded.append([block, "missing, failed, ambiguous or unexposed"])
                    continue
                group = [g[0] for g in matched]
                if not all(compatible(group[0], r) for r in group[1:]):
                    excluded.append([block, "server configuration or reference mismatch"])
                    continue
                pairs.append([r["run_id"] for r in group])
                for k in group[0]["metrics"]:
                    nums = [r["metrics"].get(k) for r in group]
                    if all(v is not None for v in nums):
                        values[k].append(sum(i * v for i, v in zip(coeff, nums)))
            effects.append(
                dict(
                    scenario=sc,
                    contrast=label,
                    blocks=pairs,
                    excluded=excluded,
                    metrics={k: stats(v) for k, v in values.items()},
                )
            )
    return summary, effects


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--road", type=Path, required=True)
    p.add_argument("--parking", type=Path, required=True)
    p.add_argument("--out", type=Path, required=True)
    a = p.parse_args()
    a.out.mkdir(parents=True, exist_ok=False)
    runs = []
    for path in sorted(
        [*a.road.glob("*/state.json"), *(a.parking / "attempts").glob("*/state.json")]
    ):
        r, series = load_attempt(path)
        runs.append(r)
        if series:
            with (a.out / (r["run_id"] + ".csv")).open("x", newline="") as f:
                writer = csv.DictWriter(
                    f, fieldnames=list(dict.fromkeys(k for s in series for k in s))
                )
                writer.writeheader()
                writer.writerows(series)
    summary, effects = summarize_runs(runs)
    (a.out / "report.json").write_text(
        json.dumps(
            dict(attempts=runs, summary=summary, effects=effects),
            indent=2,
            allow_nan=False,
        )
    )


if __name__ == "__main__":
    main()
