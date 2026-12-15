"""Exact frame/reference pairing and common error integration regressions."""

import json
import math
from pathlib import Path
import sys

import pytest

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "scripts"))
from evaluate_controller_comparison import Capture, Segment, evaluate, road_samples  # noqa: E402
from comparison_metrics import check_time_order, invalid, summarize  # noqa: E402


def test_signed_cte_speed_reverse_and_ambiguous_crossing():
    seg = Segment([[3, 0, 0, -1], [0, 0, 0, 0]])
    assert seg.project(1.5, 1)[:3] == pytest.approx((1, -0.5, 1.5))
    seg = Segment([[-1, -1, 0, 1], [1, 1, 0, 1], [-1, 1, 0, 1], [1, -1, 0, 1]])
    with pytest.raises(ValueError, match="ambiguous"):
        seg.project(0, 0)
    assert seg.project(0, 0, 6)[2] > 5
    assert Segment([[0, 0, 0, 1], [0, 0, 0, 1], [2, 0, 0, 1]]).project(1, 20)[0] == 20


def test_integration_never_bridges_missing_and_supervisor():
    def point(t, e, segment=0):
        return dict(
            valid=True, time_s=t, cte=e, speed_error=e, a=t, wheel=None, segment=segment
        )

    s = summarize(
        [
            point(0, 0),
            point(0.1, 1),
            point(0.3, 2),
            invalid("missing_snapshot"),
            point(0.5, 8),
            point(0.6, 7, 1),
            point(2, 5, 1),
        ],
        0.31,
    )
    assert s["valid_time_s"] == pytest.approx(0.3)
    assert s["cte_rmse_m"] == pytest.approx(math.sqrt((0.05 + 0.5) / 0.3))
    assert s["matched"] == 6 and s["cte_max_m"] == 8
    assert s["body_jerk_rms_mps3"] == pytest.approx(1)
    assert s["wheel_rate_rms_radps"] is None


def test_reference_stamp_frame_and_witness_are_required():
    c = Capture(None, {})
    c.present = True
    c.frames[10] = dict(
        frame=10,
        time_s=31.0,
        x=4.0,
        y=2.0,
        yaw=0.0,
        v=2.0,
        a=0.1,
        lateral_a=0.0,
        wheel_angle_rad="",
    )
    points = [dict(x=0, y=0, yaw=0, speed=1), dict(x=10, y=0, yaw=0, speed=3)]
    ref = (Segment([[0, 0, 0, 1], [10, 0, 0, 3]]), points, "a")
    c.references[4_000_000_000]["a"] = ref
    r = dict(
        frame=10,
        engaged="True",
        simulation_time=5,
        trajectory_age_s=1,
        trajectory_receipt_age_s=0.05,
        x=4,
        y=2,
        yaw=0,
        cte_m=2,
        planning_target_velocity=1,
        yaw_error_rad=0,
        max_trajectory_target_velocity=3,
        carla_elapsed_seconds=31,
    )
    assert road_samples([r], c)[0]["speed_error"] == pytest.approx(0.2)
    for ts in (4.0, math.nextafter(4.0, -math.inf), math.nextafter(4.0, math.inf)):
        assert road_samples([dict(r, simulation_time=ts, trajectory_age_s=ts - 4)], c)[
            0
        ]["valid"]
    assert road_samples([dict(r, simulation_time=6, trajectory_age_s=2)], c)[0]["valid"]
    c.frames[10]["wheel_angle_rad"] = "nan"
    assert road_samples([r], c)[0]["wheel"] is None
    for changes, reason in [
        ({"frame": 11}, "missing_snapshot"),
        ({"carla_elapsed_seconds": 31.05}, "frame_time_mismatch"),
        ({"trajectory_age_s": 2.1}, "stale_reference"),
        ({"trajectory_age_s": -0.05}, "future_reference"),
        ({"trajectory_age_s": -1.0e-9}, "future_reference"),
        ({"trajectory_age_s": 2.000000001}, "stale_reference"),
        ({"trajectory_receipt_age_s": -0.05}, "stale_reference"),
        ({"trajectory_age_s": 0.9}, "no_exact_reference"),
        ({"planning_target_velocity": 2}, "reference_witness_mismatch"),
    ]:
        assert road_samples([dict(r, **changes)], c)[0]["reason"] == reason
    c.references[4_000_000_000]["b"] = ref
    assert road_samples([r], c)[0]["reason"] == "conflicting_stamp"


def test_invalid_wheel_pair_keeps_snapshot_and_next_measurement():
    import csv
    from io import StringIO
    from threading import Event
    from types import SimpleNamespace
    from comparison_observer import snapshots

    class Actor:
        id = 7
        bounding_box = SimpleNamespace(get_world_vertices=lambda pose: [pose.location])

        def get_transform(self):
            return SimpleNamespace(
                location=SimpleNamespace(x=3, y=4), rotation=SimpleNamespace(yaw=0)
            )

        def get_velocity(self):
            return SimpleNamespace(x=2.0, y=0.0)

        get_acceleration = get_velocity

        def get_control(self):
            return SimpleNamespace(throttle=0.0, brake=0.8, steer=0.0, gear=1)

        def get_wheel_steer_angle(self, _wheel):
            return next(angles)

    class World:
        frame = 0

        def wait_for_tick(self, _timeout):
            self.frame += 1
            if self.frame == 3:
                stop.set()
            return SimpleNamespace(
                frame=self.frame,
                find=lambda _: ego,
                timestamp=SimpleNamespace(elapsed_seconds=self.frame * 0.05),
            )

        def get_snapshot(self):
            return SimpleNamespace(frame=self.frame)

    angles = iter([2, -2, math.nan, 0, 2, 2])
    out, stop, errors, ego = StringIO(), Event(), [], Actor()
    snapshots(World(), ego, out, stop, errors)
    rows = list(csv.DictReader(out.getvalue().splitlines()))
    assert not errors and [r["frame"] for r in rows] == ["1", "2", "3"]
    assert (
        rows[0]["wheel_angle_exclusion"] == "Inconsistent Ackermann front wheel signs"
    )
    assert rows[1]["wheel_angle_exclusion"] == "Invalid measured front wheel angles"
    assert [r["wheel_angle_rad"] for r in rows[:2]] == ["", ""]
    assert float(rows[2]["wheel_angle_rad"]) == pytest.approx(-math.radians(2))
    assert all(float(r["a"]) == 2 for r in rows)
    assert all(float(r["carla_brake"]) == 0.8 for r in rows)


def test_filtered_jerk_on_atomic_frames_respects_gaps_and_segment_boundaries():
    from comparison_metrics import filtered_body_jerk

    frames = {i: dict(time_s=i * 0.05, a=i * 0.05) for i in range(61)}
    samples = [
        dict(valid=True, frame=i, time_s=i * 0.05, segment=0) for i in range(0, 61, 4)
    ]

    def measure():
        return filtered_body_jerk(samples, frames, 0.31)

    assert measure()["rms_mps3"] == pytest.approx(1)
    assert measure()["valid_time_s"] == pytest.approx((60 - 16) * 0.05)
    del frames[30]
    for i in range(31, 61):
        frames[i]["a"] += 100
    assert measure()["rms_mps3"] == pytest.approx(1)
    assert measure()["valid_time_s"] == pytest.approx(2 * (29 - 16) * 0.05)
    for s in samples:
        s["segment"] = s["frame"] // 12
    assert measure() == dict(rms_mps3=None, samples=0, valid_time_s=0)


def test_road_groups_use_measured_speed_even_with_positive_plan_at_red():
    from evaluate_controller_comparison import road_motion_summary

    samples = [
        dict(valid=True, time_s=i * 0.2, segment=0, v=v, cte=0, speed_error=v - 0.25)
        for i, v in enumerate((2, 2, 0, 0, 2, 2))
    ]
    rows = [dict(signal_2413="Red", distance_to_2413_stop_line_m=1)] * len(samples)
    groups = road_motion_summary(samples, rows)
    assert groups["moving"]["valid_time_s"] == pytest.approx(0.4)
    assert groups["red_wait_2413"]["speed_rmse_mps"] == pytest.approx(0.25)
    assert groups["other_low_speed"]["matched"] == 0


def test_duplicate_and_reset():
    rows = [
        dict(frame=i, t=t) for i, t in [(0, 0), (2, 0.1), (2, 0.1), (3, 0.2), (1, 0.05)]
    ]
    assert check_time_order(rows, "t") == [
        None,
        "duplicate",
        "duplicate",
        None,
        "out_of_order",
    ]


@pytest.mark.parametrize(
    "run",
    ["20261102T083932_783807Z", "20261212T074503_836520Z", "20261212T075010_148220Z"],
)
def test_archived_runs(run):
    folder = ROOT / "results/main_full_mission" / ("mission_" + run)
    if not folder.exists():
        pytest.skip("local CARLA archive absent")
    result, _, samples = evaluate(folder)
    assert result["road"]["matched"] == 0 and result["road"]["cte_rmse_m"] is None
    assert result["parking"]["match_rate"] > 0.95
    assert result["parking"]["cte_rmse_m"] > 0 and result["final_position_m"] < 0.25
    assert result["parking"]["body_accel_rms_mps2"] is None
    assert result["parking"]["excluded"]["supervisor_transition"] == 4
    assert len({r["ref_id"] for r in samples if r["valid"]}) == 1


def test_controller_tick_requires_unique_timestamp_and_hash(tmp_path):
    import hashlib
    from evaluate_controller_comparison import controller_horizon_samples

    points = [[1, 0, 0, 1], [2, 0, 0, 1]]
    ns = 4_000_000_000
    digest = hashlib.sha256(json.dumps(["map", ns, points]).encode()).hexdigest()
    item = dict(stamp_ns=ns, points=points, frame_id="map", ref_id=digest)
    path = tmp_path / "stock_horizons.jsonl"
    path.write_text(json.dumps(item) + "\n")
    (tmp_path / "controller.jsonl").write_text(
        json.dumps({"stamp_ns": ns, "kind": "osqp", "runtime_s": 0.0003}) + "\n"
    )
    row = dict(frame=5, simulation_time=4.0)
    state = dict(
        x=1.4, y=0.3, v=1, yaw=0, wheel=None, a=0, lateral_a=0, valid=True, time_s=150.0
    )

    def sample():
        return controller_horizon_samples([row], [state], tmp_path, None)[0]

    assert sample()["cte"] == pytest.approx(0.3)
    with path.open("a") as stream:
        stream.write(json.dumps(item) + "\n")
    assert sample()["reason"] == "ambiguous_controller_tick"
    row["simulation_time"] += 0.05
    assert sample()["reason"] == "no_exact_controller_tick"
    path.write_text(json.dumps(dict(item, ref_id="wrong")))
    with pytest.raises(ValueError, match="receipt"):
        sample()


def test_solver_population_includes_failed_and_skips_idle():
    from comparison_solver import nmpc_statistics

    road = [
        dict(solve_attempted="False", status="IDLE"),
        dict(
            solve_attempted="True",
            status="SUCCESS",
            solve_time_ms=4,
            iterations=3,
            cycle_time_ms=8,
            warm_start_used="False",
        ),
    ]
    parking = [dict(solver_status="SUCCESS", warm_start="True", solve_time_ms=9)]
    failures = [dict(failure="INFEASIBLE", solve_time_ms=105)]
    report = nmpc_statistics(road, parking, failures)
    assert report["overall"]["attempts"] == 3
    assert report["overall"]["success"] == 2
    assert report["overall"]["solve_ms"]["p50"] == 9
    assert report["overall"]["at_or_over_100ms"] == 1
    assert report["overall"]["iterations"]["n"] == 1
    assert report["unclassified_start"] == 1


def test_cte_uses_segment_normal_and_preserves_reverse_body_left():
    assert Segment([[0, 0, 0.4, 1], [5, 0, 0.4, 1]]).project(2, 2)[0] == pytest.approx(
        2
    )
    assert Segment([[5, 0, 0.4, -1], [0, 0, 0.4, -1]]).project(2, 2)[
        0
    ] == pytest.approx(2)


def test_incomplete_admission_does_not_enter_paired_summary():
    from controller_comparison_series import CHECKS, accepted_checks
    from summarize_controller_comparison import METRICS, paired

    checks = dict.fromkeys(CHECKS, True)
    assert accepted_checks(checks)
    assert not accepted_checks({})
    assert not accepted_checks(dict(checks, road=1))
    rows = []
    for block, modes in (
        (0, ("stock",)),
        (1, ("stock", "fixed", "adaptive")),
        (2, ("adaptive",)),
    ):
        for i, mode in enumerate(modes):
            rows.append(
                dict(
                    block=block,
                    mode=mode,
                    accepted=True,
                    **dict.fromkeys(METRICS, i + 0.1),
                )
            )
    blocks, stats, diffs = paired(rows + [dict(rows[-1], mode="stock", accepted=False)])
    assert len(blocks) == 1
    assert stats["road_cte_m"]["stock"]["sd"] is None
    assert diffs["road_cte_m"]["fixed"]["mean"] == pytest.approx(1)
    with pytest.raises(ValueError, match="Repeated"):
        paired(rows + [rows[1]])


def test_time_integral_is_invariant_to_sampling_of_constant_error():
    def sample(t):
        return dict(valid=True, time_s=t, segment=0, cte=-0.2, speed_error=0.3)

    coarse = summarize([sample(t) for t in [0, 0.2, 0.4]], 0.31)
    fine = summarize([sample(t) for t in [0, 0.03, 0.2, 0.22, 0.4]], 0.31)
    assert fine["cte_rmse_m"] == pytest.approx(coarse["cte_rmse_m"])
    assert fine["speed_rmse_mps"] == pytest.approx(coarse["speed_rmse_mps"])
    assert fine["valid_time_s"] == coarse["valid_time_s"]


def test_native_failure_retains_partial_road_and_missing_parking():
    campaign = ROOT / "results/final_comparison/20261215_baseline"
    trial = campaign / "01-adaptive-20261215T015053_696769Z"
    if not (trial / "trial.json").is_file():
        pytest.skip("Local 12/15 odometry failure archive absent")
    record = json.loads((trial / "trial.json").read_text())
    summary, _, _ = evaluate(
        Path(record["mission"]), trial / "capture", Path(record["full"])
    )
    assert summary["status"] == "FAILED"
    assert "Odometry stream stale" in summary["failure_reason"]
    assert summary["road"]["matched"] > 0
    assert summary["parking"]["matched"] == 0
    assert (
        summary["parking"]["cte_rmse_m"] is None and summary["final_position_m"] is None
    )


def test_stopped_distance_and_minimum_red_distance_remain_distinct():
    trial = (
        ROOT
        / "results/final_comparison/20261215_baseline/00-adaptive-20261215T015416_568345Z"
    )
    if not (trial / "trial.json").is_file():
        pytest.skip("Local 12/15 RED crossing archive absent")
    record = json.loads((trial / "trial.json").read_text())
    summary, _, _ = evaluate(
        Path(record["mission"]), trial / "capture", Path(record["full"])
    )
    assert summary["red_overshoot"] is True
    assert summary["red_stop_distance_m"] > 0
    assert summary["minimum_red_stop_line_distance_m"] == pytest.approx(-0.00283209258)
    assert (
        summary["road_safe_stop"] is True and summary["road_ownership_restored"] is True
    )
    assert summary["speed_override_restored"] is False
    assert any("Service timeout" in msg for msg in summary["main_cleanup_errors"])
