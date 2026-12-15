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


def export(source, dest):
    dest.mkdir(parents=True, exist_ok=False)
    report = json.loads((source / "report.json").read_text())
    rows = []
    for run in report["attempts"]:
        rows.append(
            dict(
                run_id=run["run_id"],
                scenario=run["scenario"],
                arm=run["mode"],
                block=run["block"],
                stage=run["stage"],
                outcome=run["status"],
                child_started=run.get("started"),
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
    a = p.parse_args()
    export(a.source, a.dest)
