"""Summarize actual solver work separately from callback and command delivery time."""

import json
import math

from comparison_metrics import distribution


def numeric(rows, key):
    return [
        float(r[key])
        for r in rows
        if r.get(key) not in (None, "", "unavailable") and math.isfinite(float(r[key]))
    ]


def nmpc_statistics(road, park, failed):
    samples = []
    for source, rows, warm, status in [
        ("road", road, "warm_start_used", "status"),
        ("parking", park, "warm_start", "solver_status"),
    ]:
        for r in rows:
            if source == "road" and r.get("solve_attempted") != "True":
                continue
            samples.append(
                dict(
                    domain=source,
                    warm=r.get(warm),
                    status=r.get(status),
                    solve_ms=r.get("solve_time_ms"),
                    iterations=r.get("iterations"),
                    violation=r.get("constraint_violation"),
                    cycle_ms=r.get("cycle_time_ms"),
                )
            )
    for r in failed:
        samples.append(
            dict(
                domain="parking",
                status=r.get("failure"),
                warm=None,
                solve_ms=r.get("solve_time_ms"),
                violation=r.get("constraint_violation"),
            )
        )

    def stats(rows):
        return dict(
            attempts=len(rows),
            success=sum(r["status"] == "SUCCESS" for r in rows),
            unsuccessful=sum(r["status"] != "SUCCESS" for r in rows),
            solve_ms=distribution(numeric(rows, "solve_ms")),
            violation=distribution(numeric(rows, "violation")),
            iterations=distribution(numeric(rows, "iterations")),
            cycle_ms=distribution(numeric(rows, "cycle_ms")),
            at_or_over_100ms=sum(ms >= 100 for ms in numeric(rows, "solve_ms")),
        )

    return dict(
        overall=stats(samples),
        by_domain={
            s: stats([r for r in samples if r["domain"] == s])
            for s in ("road", "parking")
        },
        by_initial_guess={
            s: stats([r for r in samples if r["warm"] == v])
            for s, v in [("cold", "False"), ("warm", "True")]
        },
        unclassified_start=sum(r["warm"] not in ("False", "True") for r in samples),
        state_to_actuator_ms=None,
    )


def stock_statistics(capture_dir, road_rows):
    engaged = [float(r["simulation_time"]) for r in road_rows if r["engaged"] == "True"]
    f = capture_dir / "controller.jsonl" if capture_dir else None
    rows = []
    if f and f.is_file() and engaged:
        with f.open() as stream:
            for line in stream:
                r = json.loads(line)
                if min(engaged) <= r["stamp_ns"] * 1.0e-9 <= max(engaged):
                    rows.append(r)
    qp = [r for r in rows if r["kind"] == "osqp" and r["runtime_s"] > 0]
    return dict(
        osqp_reported_runtime_ms=distribution([r["runtime_s"] * 1000 for r in qp]),
        qp_iterations=distribution([r["iterations"] for r in qp]),
        processing_ms={
            axis: distribution([r["duration_ms"] for r in rows if r["kind"] == axis])
            for axis in ("lateral", "longitudinal")
        },
        solver_failure_count=None,
        state_to_actuator_ms=None,
    )
