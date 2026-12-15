"""Compute common road and parking metrics from a single Main mission, offline."""

import argparse
from collections import defaultdict
import csv
import hashlib
import json
import math
from pathlib import Path
import sys

import yaml

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "ros2_ws/src/project_support"))
from project_support.demo_hud_data import tracking, wrap  # noqa: E402
from project_support.parking_speed import ParkingSpeedProfile  # noqa: E402
from project_support.reference_adapters import parking_reference  # noqa: E402
from project_support.reference_trajectory import FinalGoal  # noqa: E402
from comparison_metrics import (  # noqa: E402
    Segment,
    check_time_order,
    filtered_body_jerk,
    frame_index,
    invalid,
    summarize,
)
from comparison_solver import nmpc_statistics, stock_statistics  # noqa: E402


def read_csv(path):
    if not path.exists():
        return []
    with path.open() as stream:
        return list(csv.DictReader(stream))


def read_report(path):
    return yaml.safe_load(path.read_text()) or {} if path.is_file() else {}


def tag_exclusions(samples, rows, clock, segment=None):
    """Keep the original frame and time on excluded rows for coverage auditing."""
    for sample, row in zip(samples, rows):
        if not sample.get("valid"):
            t = float(row[clock])
            sample.update(
                frame=int(row["frame"]),
                time_s=t if math.isfinite(t) else None,
                segment=int(row[segment]) if segment else 0,
            )


class Capture:
    def __init__(self, folder, mission):
        self.frames, self.counts = {}, {}
        self.references = defaultdict(dict)
        self.present = folder is not None
        if folder is None:
            return
        meta = json.loads((folder / "meta.json").read_text())
        egos = [
            v for v in mission.get("before_inventory", []) if v["role"] == "ego_vehicle"
        ]
        if (
            len(egos) != 1
            or (meta["world_id"], meta["ego_id"], meta["vehicle"])
            != (mission.get("world_id"), egos[0]["id"], egos[0]["model"])
            or meta["map"].split("/")[-1] != "Town05"
            or meta["physics_step_s"] != 0.05
        ):
            raise ValueError("Capture world, vehicle or simulation settings mismatch")
        frames = read_csv(folder / "frames.csv")
        self.frames, self.counts = frame_index(frames)
        for row, error in zip(frames, check_time_order(frames, "time_s")):
            if error:
                self.frames.pop(int(row["frame"]), None)
        with (folder / "planning.jsonl").open() as stream:
            for line in stream:
                msg = json.loads(line)
                ns, points, ref_id = msg["stamp_ns"], msg["points"], msg["ref_id"]
                payload = [msg["frame_id"], ns, points]
                if (
                    hashlib.sha256(
                        json.dumps(payload, allow_nan=False).encode()
                    ).hexdigest()
                    != ref_id
                ):
                    raise ValueError("Planning reference content hash mismatch")
                if ref_id not in self.references[ns]:
                    geometry = (
                        Segment(points) if points and msg["frame_id"] == "map" else None
                    )
                    self.references[ns][ref_id] = (
                        geometry,
                        [dict(x=x, y=y, yaw=yaw, speed=v) for x, y, yaw, v in points],
                        ref_id,
                    )

    def state(self, row, time_field, legacy=False):
        frame, ts = int(row["frame"]), float(row[time_field])
        if not self.present:
            if not legacy:
                raise ValueError("no_atomic_frame_capture")
            return dict(
                x=float(row["x"]),
                y=float(row["y"]),
                yaw=float(row["yaw"]),
                v=float(row["signed_speed_mps"]),
                a=None,
                wheel=None,
            )
        observed = self.frames.get(frame)
        if observed is None:
            raise ValueError(
                "duplicate_or_disordered_frame"
                if self.counts.get(frame)
                else "missing_snapshot"
            )
        if abs(float(observed["time_s"]) - ts) > 1.0e-6:
            raise ValueError("frame_time_mismatch")
        state = {
            k: float(observed[k]) for k in ("x", "y", "yaw", "v", "a", "lateral_a")
        }
        try:
            wheel = float(observed.get("wheel_angle_rad") or "nan")
        except ValueError:
            wheel = math.nan
        state["wheel"] = wheel if math.isfinite(wheel) else None
        return state


def measured(row, ts, segment, state, reference, ref_id, previous=None):
    if any(not math.isfinite(v) for v in state.values() if v is not None):
        raise ValueError("nonfinite_state")
    cte, target, along, curvature = reference.project(state["x"], state["y"], previous)
    return dict(
        valid=True,
        frame=int(row["frame"]),
        time_s=ts,
        segment=segment,
        ref_id=ref_id,
        cte=cte,
        speed_error=state["v"] - target,
        progress=along,
        curvature=curvature,
        **state,
    )


def road_samples(rows, capture):
    samples = []
    for row, order_error in zip(rows, check_time_order(rows, "simulation_time")):
        if row["engaged"] != "True":
            samples.append(invalid("outside_phase"))
            continue
        try:
            if order_error:
                raise ValueError(order_error)
            ts = float(row["simulation_time"])
            age, receipt = (
                float(row["trajectory_age_s"]),
                float(row["trajectory_receipt_age_s"]),
            )
            if not math.isfinite(age) or not 0 <= receipt <= 2:
                raise ValueError("stale_reference")
            ns = round((ts - age) * 1.0e9)
            age_ns = round(ts * 1.0e9) - ns
            if age_ns < 0:
                raise ValueError("future_reference")
            if age_ns > 2_000_000_000:
                raise ValueError("stale_reference")
            variants = capture.references.get(ns, {})
            if len(variants) != 1:
                raise ValueError(
                    "conflicting_stamp" if variants else "no_exact_reference"
                )
            geometry, points, identity = next(iter(variants.values()))
            if geometry is None:
                raise ValueError("invalid_reference")
            # Verify the planner payload against independent fields from that Main callback.
            # Existing nearest-point CTE is used ONLY as a join witness.
            witness = tracking([float(row[k]) for k in ("x", "y", "yaw")], points)
            pairs = (
                (witness["cte"], "cte_m"),
                (witness["target"], "planning_target_velocity"),
                (witness["yaw_error"], "yaw_error_rad"),
                (max(p["speed"] for p in points), "max_trajectory_target_velocity"),
            )
            if any(
                not math.isclose(value, float(row[key]), rel_tol=1.0e-7, abs_tol=1.0e-6)
                for value, key in pairs
            ):
                raise ValueError("reference_witness_mismatch")
            state = capture.state(row, "carla_elapsed_seconds")
            samples.append(
                measured(
                    row,
                    float(row["carla_elapsed_seconds"]),
                    0,
                    state,
                    geometry,
                    identity,
                )
            )
        except (KeyError, TypeError, ValueError) as exc:
            samples.append(invalid(str(exc)))
    return samples


def road_motion_summary(samples, rows):
    """Stratify by observed motion and the signal validator's RED stop window."""
    states = []
    for sample, row in zip(samples, rows):
        try:
            distance = float(row.get("distance_to_2413_stop_line_m") or "nan")
        except ValueError:
            distance = math.nan
        if not sample.get("valid"):
            states.append(None)
        elif abs(sample["v"]) >= 0.15:
            states.append("moving")
        elif row.get("signal_2413") not in (
            "Red",
            "Yellow",
            "Green",
        ) or not math.isfinite(distance):
            states.append("unclassified_low_speed")
        elif row.get("signal_2413") == "Red" and 0 <= distance <= 15:
            states.append("red_wait_2413")
        else:
            states.append("other_low_speed")
    result = {}
    for label in (
        "moving",
        "red_wait_2413",
        "other_low_speed",
        "unclassified_low_speed",
    ):
        group = summarize(
            [
                s if state == label else invalid("outside_phase")
                for s, state in zip(samples, states)
            ],
            0.31,
        )
        result[label] = {
            k: group[k]
            for k in (
                "matched",
                "intervals",
                "valid_time_s",
                "cte_rmse_m",
                "speed_rmse_mps",
            )
        }
    return result


def parking_samples(folder, rows, capture, report):
    reference_file = folder / "reference.json"
    if not reference_file.is_file():
        return [
            invalid(
                "no_archived_reference" if r["phase"] == "FOLLOW" else "outside_phase"
            )
            for r in rows
        ]
    ref = json.loads(reference_file.read_text())
    path = read_report(folder / "path.yaml")
    if (
        ref["trajectory_id"] != folder.name
        or ref["frame_id"] != "map"
        or ref["source"] != "hybrid_astar_parking"
        or ref["reference_point"] != "carla_actor_origin"
        or path.get("coordinates") != "ROS map"
        or ref["source_point_count"] != len(path["path"])
    ):
        raise ValueError("Parking reference identity, geometry or coordinates mismatch")
    goal = report["target_pose"]
    expected = parking_reference(
        path["path"],
        trajectory_id=folder.name,
        final_goal=FinalGoal("parking_goal", goal["x"], goal["y"], goal["yaw"]),
        profile=ParkingSpeedProfile(**report["parking_speed_profile"]),
        dt=None,
    )
    if (
        len(ref["points"]) != len(expected.points)
        or any(
            vars(p) != archived for p, archived in zip(expected.points, ref["points"])
        )
        or vars(expected.final_goal) != ref["final_goal"]
    ):
        raise ValueError(
            "Archived parking reference differs from path, goal or speed profile"
        )
    segments = defaultdict(list)
    for p in ref["points"]:
        sid = p["segment_id"]
        if p["direction"] != path["directions"][sid]:
            raise ValueError("Parking reference direction disagrees with path")
        segments[sid].append([p[k] for k in ("x", "y", "yaw", "v_ref")])
    geometry = {sid: Segment(pts) for sid, pts in segments.items()}
    samples, along = [], None
    for i, (row, error) in enumerate(zip(rows, check_time_order(rows, "time_s"))):
        previous = rows[i - 1] if i else None
        if row["phase"] != "FOLLOW":
            samples.append(invalid("outside_phase"))
            along = None
            continue
        try:
            if error:
                raise ValueError(error)
            if (
                previous is None
                or previous["phase"] != "FOLLOW"
                or previous["segment"] != row["segment"]
            ):
                raise ValueError("supervisor_transition")
            sid = int(row["segment"])
            if (
                not 0 <= sid < len(path["directions"])
                or int(row["actual_gear"]) != path["directions"][sid]
            ):
                raise ValueError("segment_gear_mismatch")
            state = capture.state(row, "time_s", legacy=True)
            sample = measured(
                row,
                float(row["time_s"]),
                sid,
                state,
                geometry[sid],
                ref["trajectory_id"],
                along,
            )
            along = sample["progress"]
            samples.append(sample)
        except (ValueError, KeyError, TypeError) as exc:
            along = None
            samples.append(invalid(str(exc)))
    return samples


def controller_horizon_samples(rows, road, capture_dir, full):
    """Secondary metric using only unique, same-ROS-tick controller debug horizons."""
    horizons = defaultdict(list)
    solves = defaultdict(list)
    if full:
        for control in read_csv(full / "control.csv"):
            if control["published"] == "True" and control["success"] == "True":
                solves[round(float(control["sim_time"]) * 1.0e9)].append(
                    control["trajectory_id"]
                )
    elif (capture_dir / "controller.jsonl").is_file():
        with (capture_dir / "controller.jsonl").open() as stream:
            for diag in map(json.loads, stream):
                if diag["kind"] == "osqp" and diag["runtime_s"] > 0:
                    solves[diag["stamp_ns"]].append("stock")
    path = (
        full / "context_horizons.jsonl"
        if full
        else capture_dir / "stock_horizons.jsonl"
    )
    if path.is_file():
        with path.open() as stream:
            for line in stream:
                item = json.loads(line)
                if full:
                    if item["phase"] != "ROAD":
                        continue
                    stamp = round(item["sim_time"] * 1.0e9)
                    points = [
                        [p[k] for k in ("x", "y", "yaw", "v_ref")]
                        for p in item["reference"]
                    ]
                    ref_id = item["trajectory_id"]
                else:
                    stamp, points, ref_id = (
                        item["stamp_ns"],
                        item["points"],
                        item["ref_id"],
                    )
                    payload = [item["frame_id"], stamp, points]
                    if (
                        item["frame_id"] != "map"
                        or ref_id
                        != hashlib.sha256(
                            json.dumps(payload, allow_nan=False).encode()
                        ).hexdigest()
                    ):
                        raise ValueError("Invalid Stock solver horizon receipt")
                horizons[stamp].append((ref_id, points))
    samples = []
    for row, common in zip(rows, road):
        if not common.get("valid"):
            samples.append(common)
            continue
        stamp = round(float(row["simulation_time"]) * 1.0e9)
        candidates = horizons.get(stamp, [])
        if len(candidates) != 1:
            samples.append(
                invalid(
                    "ambiguous_controller_tick"
                    if candidates
                    else "no_exact_controller_tick"
                )
            )
            continue
        identity, points = candidates[0]
        if solves[stamp] != [identity if full else "stock"]:
            samples.append(invalid("no_unique_matching_solve"))
            continue
        state = {
            k: common[k] for k in ("x", "y", "yaw", "v", "a", "wheel", "lateral_a")
        }
        try:
            samples.append(
                measured(row, common["time_s"], 0, state, Segment(points), identity)
            )
        except ValueError as exc:
            samples.append(invalid(str(exc)))
    return samples


def evaluate(mission, capture_dir=None, full=None):
    result = read_report(mission / "result.yaml")
    if not result:
        raise ValueError("Missing terminal Main report")
    capture = Capture(capture_dir, result)
    road_rows = read_csv(mission / "road_telemetry.csv")
    road = road_samples(road_rows, capture)
    tag_exclusions(road, road_rows, "carla_elapsed_seconds")
    parking = []
    folders = list((mission / "parking").glob("*/result.yaml"))
    park = {}
    final_position = final_yaw = None
    if len(folders) > 1:
        raise ValueError("Ambiguous parking runs")
    if folders:
        folder = folders[0].parent
        park = read_report(folders[0])
        rows = read_csv(folder / "telemetry.csv")
        if (
            rows
            and capture.present
            and (
                park.get("world_id") != result["world_id"]
                or park.get("vehicle_actor_id")
                != next(
                    v["id"]
                    for v in result["before_inventory"]
                    if v["role"] == "ego_vehicle"
                )
            )
        ):
            raise ValueError("Parking belongs to a different world or ego")
        parking = parking_samples(folder, rows, capture, park)
        tag_exclusions(parking, rows, "time_s", "segment")
        if (
            rows
            and park.get("state") == "PARKED"
            and rows[-1]["phase"] == "PARKED_HOLD"
        ):
            goal = park["target_pose"]
            try:
                state = capture.state(rows[-1], "time_s", legacy=True)
            except ValueError:
                state = None
            if state:
                final_position = math.hypot(
                    state["x"] - goal["x"], state["y"] - goal["y"]
                )
                final_yaw = abs(math.degrees(wrap(state["yaw"] - goal["yaw"])))
    sig = result.get("signal") or {}
    if not sig:
        children = list((mission / "signal").glob("*/traffic_signal_validation.yaml"))
        if len(children) == 1:
            sig = read_report(children[0])
    summary = dict(
        mission=mission.name,
        status=result.get("status", "INCOMPLETE"),
        main_cleanup_errors=result.get("cleanup_errors"),
        speed_override_restored=(result.get("speed_override") or {}).get("restored"),
        pose_basis="atomic_CARLA_frame" if capture.present else "archived_loop_pose",
        reference_basis="Main active planner input / per-run static parking profile",
        signal_status=sig.get("status"),
        failure_reason=sig.get("reason")
        if sig.get("status") == "FAILED"
        else result.get("error"),
        red_stop_distance_m=sig.get("stop_line_remaining_m"),
        minimum_red_stop_line_distance_m=sig.get("minimum_red_stop_line_distance_m"),
        green_restart_latency_s=sig.get("restart_latency_s"),
        gear_transitions=park.get("actual_gear_transitions"),
        road=summarize(road, 0.31),
        parking=summarize(parking, 0.076),
        parked=park.get("state"),
        final_position_m=final_position,
        final_yaw_deg=final_yaw,
        road_or_mission_collision_events=(
            len(result["collisions"])
            if isinstance(result.get("collisions"), list)
            else None
        ),
        parking_collisions=park.get("collision_count"),
        red_overshoot=sig.get("red_overshoot"),
        both_crossings_green=(
            sig.get("stop_line_crossing_green") and sig.get("signal_2395_green_pass")
        ),
        min_clearance_m=park.get("minimum_clearance_m")
        if park.get("minimum_clearance_basis") == "measured_swept_drive"
        else None,
        parking_profile=park.get("parking_speed_profile"),
        world_id=result.get("world_id"),
    )
    if full:
        proof = read_report(full / "validation.yaml")
        if [Path(p).name for p in proof.get("main_directories", [])] != [mission.name]:
            raise ValueError("Road solver evidence belongs to a different mission")
        summary["road_safe_stop"] = proof.get("safe_stop")
        ownership = read_report(full / "controller_ownership.yaml")
        summary["road_ownership_restored"] = ownership.get("restored")
        park_rows, failures = [], []
        if folders:
            park_rows = read_csv(folder / "parking_control.csv")
            predictions = folder / "parking_predictions.jsonl"
            if predictions.is_file():
                with predictions.open() as stream:
                    failures = [r for r in map(json.loads, stream) if r.get("failure")]
        summary["solver"] = nmpc_statistics(
            read_csv(full / "control.csv"), park_rows, failures
        )
    elif result.get("controller_mode", "stock") == "stock":
        summary["solver"] = stock_statistics(capture_dir, road_rows)
    else:
        summary["solver"] = None
    if capture.present:
        summary["road_motion_groups"] = road_motion_summary(road, road_rows)
        summary["filtered_body_jerk_20hz"] = {
            "road": filtered_body_jerk(road, capture.frames, 0.31),
            "parking": filtered_body_jerk(parking, capture.frames, 0.076),
        }
        local = controller_horizon_samples(road_rows, road, capture_dir, full)
        tag_exclusions(local, road_rows, "carla_elapsed_seconds")
        summary["road_controller_horizon"] = summarize(local, 0.31)
        for common, internal in zip(road, local):
            if common.get("valid"):
                common["controller_ref_id"] = internal.get("ref_id")
                common["controller_cte_m"] = internal.get("cte")
                common["controller_ref_exclusion"] = internal.get("reason")
    return summary, road, parking


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("mission", type=Path)
    parser.add_argument("--capture", type=Path)
    parser.add_argument(
        "--road-run", type=Path, help="Linked NMPC FULL evidence directory"
    )
    parser.add_argument("--output", required=True, type=Path)
    args = parser.parse_args()
    summary, road, parking = evaluate(args.mission, args.capture, args.road_run)
    args.output.mkdir(parents=True, exist_ok=False)
    (args.output / "metrics.json").write_text(
        json.dumps(summary, allow_nan=False, indent=2)
    )
    for name, rows in [("road", road), ("parking", parking)]:
        with (args.output / (name + ".jsonl")).open("x") as output:
            for row in rows:
                output.write(json.dumps(row, allow_nan=False) + "\n")
    print(args.output / "metrics.json")


if __name__ == "__main__":
    main()
