"""Validate registered parking starts against the surveyed map before live operation."""

import argparse
from dataclasses import replace
import json
from pathlib import Path
import sys

import yaml

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[1]
sys.path.insert(0, str(ROOT / "ros2_ws/src/project_support"))
from project_support.hybrid_astar_parking import (
    CollisionMap,
    HybridAStar,
    Vehicle,
    path_metadata,
    swept_path_clearance,
)
from project_support.parking_maneuver import apply_maneuver, plan_maneuver
from project_support.parking_scene import apply_layout


def validate(scenario):
    layout_dir = ROOT / "configs/generated/validation/candidate_0136_verified"
    maneuver = yaml.safe_load(
        (ROOT / "configs/parking/reverse_candidate_0136.yaml").read_text()
    )
    scene = yaml.safe_load((ROOT / maneuver["scene_config"]).read_text())[
        "parking_scene"
    ]
    source = yaml.safe_load((layout_dir / "validation.yaml").read_text())["candidate"][
        "parking"
    ]
    config = apply_maneuver(apply_layout(source, scene), maneuver)
    saved = yaml.safe_load((ROOT / maneuver["collision_map_file"]).read_text())
    case = yaml.safe_load((HERE / "scenarios.yaml").read_text())[scenario]
    start = list(saved["handoff_actual"])
    start[0] += case["offset_map_x_m"]
    start[1] += case["offset_map_y_m"]
    start[2] += case["offset_yaw_rad"]
    goal = [config["goal_pose"][k] for k in ("x", "y", "yaw")]
    car = Vehicle(**saved["handoff_vehicle"])
    grid = CollisionMap(
        saved["boxes"][:-3],
        saved["bounds"],
        replace(car, margin=saved["planning_margin_m"]),
        goal,
        slot_yaw=config["slot_inward_yaw"],
    )
    planner = HybridAStar(grid, swept=True)
    path = plan_maneuver(planner, start, config, maneuver)
    meta = path_metadata(path)
    obstacles = {**saved["static_vehicle_boxes"], **saved["parked_actor_boxes"]}
    clearance = min(
        swept_path_clearance(path, car, obstacles, grid)[
            "conservative_clearance_m"
        ].values()
    )
    checks = dict(
        free=grid.path_free(path),
        inside_slot=grid.in_slot(path[-1]),
        directions=meta["directions"] == [1, -1, 1, -1],
        clearance=clearance > 0.50,
    )
    return dict(
        scenario=scenario,
        kind="offline_measured_map",
        start=start,
        goal=goal,
        details=meta,
        clearance_m=clearance,
        checks=checks,
        passed=all(checks.values()),
    )


if __name__ == "__main__":
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--out", type=Path, required=True)
    p.add_argument("--case", choices=("P1", "P2", "P3"), action="append")
    a = p.parse_args()
    a.out.mkdir(parents=True, exist_ok=False)
    failed = False
    for case in a.case or ("P1", "P2"):
        try:
            report = validate(case)
        except Exception as e:
            report = dict(scenario=case, passed=False, error=str(e))
        (a.out / (case + ".json")).write_text(json.dumps(report, indent=2))
        failed |= not report["passed"]
    raise SystemExit(int(failed))
