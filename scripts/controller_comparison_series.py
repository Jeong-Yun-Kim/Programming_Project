"""Run counterbalanced native trials one at a time, retaining every attempt."""

import argparse
import json
from pathlib import Path
import subprocess
import sys

from evaluate_controller_comparison import read_report


MODES = ("stock", "fixed", "adaptive")
ROOT = Path(__file__).resolve().parents[1]
CHECKS = {
    "mission",
    "parked",
    "signal",
    "collision_free",
    "conditions",
    "outcomes",
    "road",
    "parking",
    "mode",
}


def accepted_checks(checks):
    return set(checks) == CHECKS and all(value is True for value in checks.values())


def conditions(mission, capture):
    """Compare the scenario inputs. Hybrid A* can replan from the handoff pose."""
    result = read_report(mission / "result.yaml")
    (park_result,) = (mission / "parking").glob("*/result.yaml")
    park = read_report(park_result)
    meta = json.loads((capture / "meta.json").read_text())
    (ego,) = [v for v in result["before_inventory"] if v["role"] == "ego_vehicle"]
    return dict(
        server=result["server_version"],
        map=meta["map"],
        vehicle=meta["vehicle"],
        step_s=meta["physics_step_s"],
        wall_step_s=result["wall_step_s"],
        weather=meta["weather"],
        config=result["config"],
        inputs=result["source_sha256"],
        parking_profile=park["parking_speed_profile"],
        goal=park["target_pose"],
        directions=park["directions"],
        map_sha256=result["signal"]["mapping"]["map_sha256"],
        # The raw pose is retained in result.yaml. These tolerances cover spawn settling.
        initial_xy_cm=[round(100 * ego["pose"][k]) for k in ("x", "y")],
        initial_yaw_mrad=round(1000 * ego["pose"]["yaw"]),
    )


def evaluate_trial(trial, output):
    record = json.loads((trial / "trial.json").read_text())
    mission = Path(record["mission"])
    capture = trial / "capture"
    command = [
        sys.executable,
        str(ROOT / "scripts/evaluate_controller_comparison.py"),
        str(mission),
        "--capture",
        str(capture),
        "--output",
        str(output),
    ]
    if record["mode"] != "stock":
        command.extend(["--road-run", record["full"]])
    subprocess.run(command, cwd=ROOT, check=True)
    return json.loads((output / "metrics.json").read_text())


def admission(trial, metrics, baseline):
    """Evidence suitability for paired estimates. Native mission status stays on record."""
    record = json.loads((trial / "trial.json").read_text())
    checks = dict(
        mission=record["status"] == "SUCCESS" and metrics["status"] == "SUCCESS",
        parked=metrics["parked"] == "PARKED",
        signal=metrics["red_overshoot"] is False
        and metrics["both_crossings_green"] is True,
        collision_free=(
            metrics["road_or_mission_collision_events"] == 0
            and metrics["parking_collisions"] == 0
        ),
        conditions=(conditions(Path(record["mission"]), trial / "capture") == baseline),
        outcomes=all(
            metrics[k] is not None
            for k in ("final_position_m", "final_yaw_deg", "min_clearance_m")
        ),
    )
    for name in ("road", "parking"):
        data = metrics[name]
        checks[name] = (
            data["match_rate"] is not None
            and data["match_rate"] >= 0.90
            and data["time_coverage"] is not None
            and data["time_coverage"] >= 0.90
            and data["valid_time_s"] > 0
            and data["body_jerk_rms_mps3"] is not None
        )
    if record["mode"] != "stock":
        proof = read_report(Path(record["context"]) / "summary.yaml")
        checks["mode"] = (
            proof.get("status") == "PASS"
            and proof.get("weight_mode") == record["mode"]
            and proof.get("adaptive_shadow") is False
        )
    else:
        checks["mode"] = (
            read_report(Path(record["mission"]) / "result.yaml")["controller_mode"]
            == "stock"
        )
    return checks


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "pilot", type=Path, help="Successful, separately identified Stock pilot trial"
    )
    parser.add_argument("--blocks", type=int, choices=range(1, 6), default=3)
    parser.add_argument("--first-block", type=int, default=1)
    args = parser.parse_args()
    pilot = args.pilot.resolve()
    campaign = pilot.parent
    analyses = campaign / "evaluation"
    analyses.mkdir(exist_ok=True)
    pilot_record = json.loads((pilot / "trial.json").read_text())
    if pilot_record["mode"] != "stock" or pilot_record["status"] != "SUCCESS":
        parser.error("Successful Stock pilot required")
    baseline = conditions(Path(pilot_record["mission"]), pilot / "capture")
    pilot_checks = analyses / pilot.name / "admission.json"
    if not pilot_checks.exists():
        metrics = evaluate_trial(pilot, analyses / pilot.name)
        checks = admission(pilot, metrics, baseline)
        with pilot_checks.open("x") as stream:
            json.dump(checks, stream, indent=2)
    if not accepted_checks(json.loads(pilot_checks.read_text())):
        parser.error("Pilot does not satisfy the common measurement contract")
    for block in range(args.first_block, args.first_block + args.blocks):
        order = (block - 1) % len(MODES)
        for mode in MODES[order:] + MODES[:order]:
            # Explicitly resume only already evaluated, uniquely accepted trials.
            existing = sorted(campaign.glob(f"{block:02d}-{mode}-*"))
            accepted = [
                p
                for p in existing
                if (analyses / p.name / "admission.json").is_file()
                and accepted_checks(
                    json.loads((analyses / p.name / "admission.json").read_text())
                )
            ]
            if len(accepted) > 1:
                parser.error(f"Multiple accepted trials in {block}/{mode}")
            if accepted:
                continue
            if any(
                json.loads((p / "trial.json").read_text()).get("mission_started")
                for p in existing
            ):
                parser.error(
                    f"Started attempt already exists for {block}/{mode}; retain the result and use a new block"
                )
            result = subprocess.run(
                [
                    sys.executable,
                    str(ROOT / "scripts/run_controller_comparison.py"),
                    str(campaign),
                    mode,
                    "--block",
                    str(block),
                ],
                cwd=ROOT,
            )
            (new,) = sorted(set(campaign.glob(f"{block:02d}-{mode}-*")) - set(existing))
            if result.returncode:
                failed = json.loads((new / "trial.json").read_text())
                if failed.get("mission") and (new / "capture/meta.json").is_file():
                    evaluate_trial(new, analyses / new.name)
                raise SystemExit(f"Native trial stopped: {new.name}")
            output = analyses / new.name
            metrics = evaluate_trial(new, output)
            checks = admission(new, metrics, baseline)
            (output / "admission.json").write_text(json.dumps(checks, indent=2))
            print(new.name, checks, flush=True)
            if not accepted_checks(checks):
                raise SystemExit(f"Review acquisition or trial conditions: {new.name}")


if __name__ == "__main__":
    main()
