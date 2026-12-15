"""Export performance, denominators and matched contrasts for slides."""

import argparse
import csv
import json
from pathlib import Path


def write(path, records, columns):
    with path.open("x", newline="") as out:
        table = csv.DictWriter(out, columns, extrasaction="ignore")
        table.writeheader()
        table.writerows(records)


def export(source, dest, planned_blocks=2):
    dest.mkdir(parents=True, exist_ok=False)
    report = json.loads((source / "report.json").read_text())
    coverage = []
    for scenario in ("R1", "R2", "P1", "P2"):
        arms = ("F", "A") if scenario.startswith("R") else ("F", "A", "B", "AB")
        for arm in arms:
            cell = [r for r in report["attempts"] if (r["scenario"], r["mode"]) == (scenario, arm)]
            actual = [r for r in cell if r["stage"] in ("road", "mission")]
            shadow = [r for r in cell if r["stage"] == "shadow"]
            done = sum(r["status"] == "SUCCESS" for r in actual)
            coverage.append(dict(scenario=scenario, arm=arm, planned_actual=planned_blocks,
                                 actual_attempts=len(actual), completed=done, failed=len(actual)-done,
                                 not_started=planned_blocks-len({r["block"] for r in actual}),
                                 shadow_attempts=len(shadow), shadow_passes=sum(r["status"] == "SUCCESS" for r in shadow)))
    write(dest / "coverage.csv", coverage, list(coverage[0]))
    rows = []
    for run in report["attempts"]:
        rows.append(
            dict(
                run_id=run["run_id"],
                scenario=run["scenario"],
                arm=run["mode"],
                applied_arm=run.get("applied_arm"),
                block=run["block"],
                stage=run["stage"],
                outcome=run["status"],
                child_started=run.get("started"),
                parking_started=run.get("parking_started"),
                failure_stage=run.get("failure_stage"),
                recorded_road_publications=run.get("movement_publications"),
                error=run.get("first_failure") or run.get("error"),
                cleanup_ok=run["cleanup_ok"],
                stack_sigsegv_count=len(run.get("stack_crashes", [])),
                source=Path(run["source"]).name if run.get("source") else "",
                collision_count=run.get("collisions"),
                safe_stop=run.get("safe_stop"),
                native_status=run.get("native_status"),
                exposure_eligible=run.get("exposure_ok"),
                metrics_error=run.get("analysis_error"),
                **{"candidate_" + k: v for k, v in run.get("shadow_candidate", {}).items()},
                **run["metrics"],
            )
        )
    write(
        dest / "runs.csv",
        rows,
        list(dict.fromkeys(k for r in rows for k in r)) or ["run_id"],
    )
    groups = []
    for key, g in report["summary"].items():
        sc, arm = key.split("/")
        for k, v in g["metrics"].items():
            groups.append(
                dict(
                    scenario=sc,
                    arm=arm,
                    metric=k,
                    attempted=g["attempted"],
                    success=g["success"],
                    run_ids=" ".join(g["run_ids"]),
                    **v,
                )
            )
    write(
        dest / "completed_metrics.csv",
        groups,
        [
            "scenario",
            "arm",
            "metric",
            "attempted",
            "success",
            "n",
            "mean",
            "sd",
            "min",
            "max",
            "run_ids",
        ],
    )
    effects = []
    for e in report["effects"]:
        fields = dict(
            scenario=e["scenario"],
            contrast=e["contrast"],
            pairs=json.dumps(e["blocks"]),
            exclusions=json.dumps(e["excluded"], ensure_ascii=False),
        )
        for k, v in e["metrics"].items():
            effects.append(dict(**fields, metric=k, **v))
        if not e["metrics"]:
            effects.append(dict(**fields, n=0))
    write(
        dest / "paired_effects.csv",
        effects,
        [
            "scenario",
            "contrast",
            "metric",
            "n",
            "mean",
            "sd",
            "min",
            "max",
            "pairs",
            "exclusions",
        ],
    )


if __name__ == "__main__":
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("source", type=Path)
    p.add_argument("dest", type=Path)
    p.add_argument("--planned-blocks", type=int, choices=(1, 2, 3), default=2)
    a = p.parse_args()
    export(a.source, a.dest, a.planned_blocks)
