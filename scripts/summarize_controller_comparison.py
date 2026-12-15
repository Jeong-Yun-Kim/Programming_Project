"""Report mission-level paired estimates and every trial/setup attempt."""

import argparse
from collections import Counter, defaultdict
import csv
import json
import math
from pathlib import Path
from statistics import mean, stdev

from controller_comparison_series import MODES, accepted_checks


METRICS = {
    "road_cte_m": ("road", "cte_rmse_m"),
    "road_cte_p95_m": ("road", "cte_p95_m"),
    "road_cte_max_m": ("road", "cte_max_m"),
    "road_speed_mps": ("road", "speed_rmse_mps"),
    "parking_cte_m": ("parking", "cte_rmse_m"),
    "parking_speed_mps": ("parking", "speed_rmse_mps"),
    "final_position_m": ("final_position_m",),
    "final_yaw_deg": ("final_yaw_deg",),
    "min_clearance_m": ("min_clearance_m",),
    "road_acceleration_mps2": ("road", "body_accel_rms_mps2"),
    "parking_acceleration_mps2": ("parking", "body_accel_rms_mps2"),
    "road_jerk_mps3": ("road", "body_jerk_rms_mps3"),
    "parking_jerk_mps3": ("parking", "body_jerk_rms_mps3"),
    "road_wheel_rate_radps": ("road", "wheel_rate_rms_radps"),
    "parking_wheel_rate_radps": ("parking", "wheel_rate_rms_radps"),
    "road_match_rate": ("road", "match_rate"),
    "parking_match_rate": ("parking", "match_rate"),
}


def estimate(values):
    """One value per mission. Sample SD is undefined at n=1."""
    values = [x for x in values if x is not None]
    if not values:
        return {"n": 0, "mean": None, "sd": None, "min": None, "max": None}
    if not all(map(math.isfinite, values)):
        raise ValueError("Nonfinite estimate")
    return dict(
        n=len(values),
        mean=mean(values),
        sd=stdev(values) if len(values) > 1 else None,
        min=min(values),
        max=max(values),
    )


def attempts(campaign, evaluation=None):
    rows = []
    evaluation = evaluation or campaign / "evaluation"
    for path in sorted(campaign.glob("*/trial.json")):
        r = json.loads(path.read_text())
        evaluated = evaluation / path.parent.name
        metrics = evaluated / "metrics.json"
        admission = evaluated / "admission.json"
        checks = json.loads(admission.read_text()) if admission.is_file() else {}
        result = json.loads(metrics.read_text()) if metrics.is_file() else {}
        row = dict(
            run=r["run_id"],
            block=r["block"],
            mode=r["mode"],
            mission_started=bool(r.get("mission_started")),
            status=r["status"],
            accepted=accepted_checks(checks),
            issues=",".join(k for k, v in checks.items() if not v),
            error=r.get("error") or result.get("failure_reason"),
            mission=r.get("mission"),
            context=r.get("context"),
            full=r.get("full"),
            parked=result.get("parked"),
            collisions=result.get("road_or_mission_collision_events"),
            parking_collisions=result.get("parking_collisions"),
            red_overshoot=result.get("red_overshoot"),
            minimum_red_stop_line_distance_m=result.get(
                "minimum_red_stop_line_distance_m"
            ),
        )
        for key, parts in METRICS.items():
            value = result
            for part in parts:
                value = value.get(part) if isinstance(value, dict) else None
            row[key] = value
        solver = result.get("solver") or {}
        domain = (
            solver.get("osqp_reported_runtime_ms", {})
            if r["mode"] == "stock"
            else solver.get("overall", {}).get("solve_ms", {})
        )
        row.update(
            {
                f"solver_{k}_ms": domain.get(k)
                for k in ("mean", "p50", "p95", "p99", "max")
            }
        )
        rows.append(row)
    return rows


def paired(rows):
    per_block = defaultdict(dict)
    for r in rows:
        if r["accepted"] and r["block"] > 0:
            group = per_block[r["block"]]
            if r["mode"] in group:
                raise ValueError(
                    f"Repeated accepted run for block {r['block']}, {r['mode']}"
                )
            group[r["mode"]] = r
    complete = [
        records
        for _, records in sorted(per_block.items())
        if set(records) == set(MODES)
    ]
    stats = {}
    differences = {}
    for key in METRICS:
        stats[key] = {
            mode: estimate([b[mode][key] for b in complete]) for mode in MODES
        }
        differences[key] = {
            mode: estimate(
                [
                    b["adaptive"][key] - b[mode][key]
                    for b in complete
                    if b["adaptive"][key] is not None and b[mode][key] is not None
                ]
            )
            for mode in ("stock", "fixed")
        }
    return complete, stats, differences


def plot(blocks, output):
    import matplotlib

    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    fig, axes = plt.subplots(1, 3, figsize=(10, 3.7), layout="constrained")
    metrics = (
        ("road_cte_m", "Road CTE RMSE (m)"),
        ("parking_cte_m", "Parking CTE RMSE (m)"),
        ("final_position_m", "Final position error (m)"),
    )
    for ax, (key, title) in zip(axes, metrics):
        for block in blocks:
            ax.plot(
                ["Stock", "Fixed", "Adaptive"],
                [block[m][key] for m in MODES],
                marker="o",
                alpha=0.8,
                label=f"Block {block['stock']['block']}",
            )
        ax.set(title=title, ylim=(0, None))
        ax.grid(axis="y", alpha=0.25)
    axes[-1].legend()
    fig.savefig(output, dpi=180)
    plt.close(fig)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("campaign", type=Path)
    parser.add_argument(
        "--evaluation", type=Path, help="Separate directory of re-evaluated runs"
    )
    parser.add_argument("--output", required=True, type=Path)
    args = parser.parse_args()
    rows = attempts(args.campaign, args.evaluation)
    if not rows:
        parser.error("No trial manifests found")
    complete, stats, differences = paired(rows)
    args.output.mkdir(parents=True, exist_ok=False)
    with (args.output / "individual.csv").open("x", newline="") as stream:
        writer = csv.DictWriter(stream, fieldnames=list(rows[0]))
        writer.writeheader()
        writer.writerows(rows)
    counts = {
        population: dict(Counter(r["status"] for r in rows if predicate(r)))
        for population, predicate in [
            ("setup_only", lambda r: not r["mission_started"]),
            (
                "pilot_missions",
                lambda r: r["block"] == 0
                and r["mode"] == "stock"
                and r["mission_started"],
            ),
            (
                "recovery_missions",
                lambda r: r["block"] == 0
                and r["mode"] != "stock"
                and r["mission_started"],
            ),
            ("baseline_missions", lambda r: r["block"] > 0 and r["mission_started"]),
        ]
    }
    report = dict(
        counts=counts,
        complete_blocks=[b["stock"]["block"] for b in complete],
        metric_per_run=stats,
        paired_adaptive_minus_comparator=differences,
        per_mission_solver_ms={
            k: {
                mode: estimate(
                    [block[mode]["solver_" + k + "_ms"] for block in complete]
                )
                for mode in MODES
            }
            for k in ("mean", "p50", "p95", "p99", "max")
        },
    )
    (args.output / "paired.json").write_text(
        json.dumps(report, indent=2, allow_nan=False)
    )
    if complete:
        plot(complete, args.output / "paired_errors.png")
    print(json.dumps(dict(counts=counts, complete_blocks=report["complete_blocks"])))


if __name__ == "__main__":
    main()
