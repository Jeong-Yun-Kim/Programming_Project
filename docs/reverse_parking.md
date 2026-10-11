# Reverse parking infrastructure

Status: **offline reverse-entry proposal validated; reverse live acceptance is
pending**. The active plan is [reverse_parking.md](exec-plans/active/reverse_parking.md).
No NMPC is implemented. Original forward fixtures, Stock controller, scene
geometry, historical evidence and local Demo HUD work are preserved.

## Goal geometry and direction

The realistic target is CARLA actor origin `(-87.929109, 58.954211)` in ROS map.
It is not the rear axle or bounding-box center. The existing final body yaw
`-3.135702273891` rad points into the slot. The closed end of that slot is in
that same inward direction; reverse entry from the existing open mouth requires
an outward final body heading.

`configs/parking/reverse_candidate_0136.yaml` is an explicit **proposal**, with
body goal yaw `0.005890379699` rad and the original slot inward axis unchanged.
The center, slot polygon, parked MKZ poses, barriers and road approach are
identical to the measured scene. The proposal needs the user's target-heading
decision before its reverse live validation. Existing defaults still execute
the original forward fixture.

Every planner sample remains `[x, y, body_yaw, direction]`, with direction +1/-1.
Reverse velocity is negative; body yaw is never flipped when gear changes.
The planner internally propagates the measured rear axle, converts back to
actor origin, and uses measured bbox offset for SAT footprint validation.

## Planning and cusp

Existing Hybrid A* already supports signed primitives and analytic connectors.
The original global search prefers forward through costs and first feasible
analytic expansion; it does not impose a terminal direction. A direct outward
goal search exhausted 120 seconds. The separate maneuver uses the existing
planner for three geometric stages:

1. Forward approach to the surveyed entrance.
2. Forward setup in the clear aisle at the explicitly configured staging pose.
3. Reverse entry and final alignment into the original slot.

Stages 1 and 2 form a single forward segment. The staging pose is the sole cusp.
Its geometry comes from measured wheelbase/steering and slot exit space; a short
setup conflicted with the existing wall, so the candidate extends into the
clear aisle. There is no small inserted reverse correction solely to satisfy
a direction-change test. This is a deterministic feasible maneuver, not a
globally optimal path claim.

`path_metadata()` supplies sample `segment_id`, `direction`, `is_stop`,
`is_cusp`, `is_final_goal` and segment lengths. A shared cusp pose appears in
both adjacent segments. All forward/reverse edges and cusp sweeps retain the
same conservative SAT checking and .30 m planning margin. Runtime margin is
.10 m. Parked-car clearance is additionally measured by .025 m maximum body
corner steps and a conservative distance lower bound.

## Stop and gear supervisor

The existing `ParkingFollower` remains the control owner beneath the runner:

`FOLLOW → BRAKE → SHIFT → FOLLOW → PARKED_HOLD → PARKED`

At a cusp, target signed speed becomes zero and brake is held in the measured
gear. Speed must remain **<0.08 m/s for 0.3 s** before SHIFT requests the next
gear. Feedback must match the requested gear while braked for **0.2 s** before
FOLLOW. Movement resets stop/confirmation timers. Missing confirmation fails
after 3 s; a feedback change in FOLLOW fails immediately. Nearness to the final
goal never bypasses this supervisor. CARLA ↔ ROS conversion is unchanged.

Final success requires position <=.20 m, yaw <=4 degrees, speed <=.05 m/s for
a continuous 1 s, complete body inside the slot, zero collision events, and
positive swept clearance. Existing stopping drift-abort bounds remain .30 m /
5 degrees. These are follower infrastructure criteria, not the future .10 m
NMPC research target.

The runner independently records physical signed displacement with actual gear
feedback; requesting reverse or reporting reverse gear alone cannot satisfy
reverse-motion acceptance. It also rejects any observed gear transition above
the stop threshold or without the preceding brake-held command.

## Commands and evidence

Offline Stage A (no CARLA motion):

```bash
python3 scripts/validate_reverse_parking.py \
  --maneuver-config configs/parking/reverse_candidate_0136.yaml
python3 scripts/validate_reverse_parking.py \
  --maneuver-config configs/parking/reverse_candidate_0136.yaml --start handoff_actual
```

After resolving the goal-heading proposal, the parking-only runner accepts the
explicit maneuver without changing its original default:

```bash
bash scripts/run_full_mission_parking.sh scene-drive \
  --maneuver-config configs/parking/reverse_candidate_0136.yaml \
  --output-dir results/parking/reverse_validation
```

Use an empty Epic server for isolated fixtures; `--load-town05` is only for an
empty server. Do not start a fixture over an existing road ego/interface.
Handoff mode can accept the same explicit scene/maneuver arguments while the
existing interface remains the only tick/control writer. Full mission wrapper
routing is intentionally not changed before Stage B/C succeeds.

New evidence is timestamped under `results/parking/reverse_validation/`:
`path.yaml`, `result.yaml`, and for live drives `telemetry.csv`, collision map
and simulator images. Result files distinguish PARKING_PATH, PARKING_DRIVE and
FULL_MISSION; offline success never implies a live drive succeeded. Source and
config SHA256 hashes accompany the reports. See the active plan for exact runs.

Checked-in copies of the selected reports, path, forward-drive telemetry and
test/build logs are under
[`configs/generated/validation/reverse_parking_20261011/`](../configs/generated/validation/reverse_parking_20261011/evidence_index.yaml).
The index maps each unchanged copy to its original local path and SHA256.
The regression count includes pre-existing local Demo HUD tests; that HUD work
is preserved separately and is not part of the reverse parking commit.

The existing HUD reads streamed actual gear and coarse PARKING/PARKED status.
Its files remain untouched. Detailed BRAKE/SHIFT/FOLLOW phases are recorded in
parking telemetry; they are not falsely presented as a new HUD feature.

## Validation and limitations

Both measured offline starts pass with two motion segments and one cusp:
forward 39.865/40.476 m, reverse 18.646 m; conservative left/right clearance
approximately .951 m, exact final body pose and complete slot containment.
The original forward fixture's live path and drive also pass with unchanged
geometry: final position .197046 m, yaw .645584 degrees, speed .000015583 m/s,
1 s hold, valid complete slot footprint, zero collisions and executed swept
clearance .785441 m. This drive contains no reverse segment and does not count
toward the reverse live acceptance. Focused checks: 46 passed; full functional
and installed-interface regression: 196 passed, no skips, two existing
deprecation warnings. The requested support-package build passed.
Reverse physical motion, three repeat runs, road handoff and full NPC/signal
mission are **not yet validated**. Do not report this task as completed.

The maneuver is specific to the surveyed Town05 fixture. Live geometry is
rebuilt with actual parked actors before planning. A failed search, uncertain
steering response, gear mismatch or collision disagreement stops validation;
the target and clearance limits must not be silently relaxed.

Future connection (not implemented): Hybrid A*/Autoware trajectory → reference
with signed speed and cusp stop flags → NMPC → existing stop/gear supervisor.
The current four-value actuator request and single CARLA writer remain the
execution boundary. A future tracker must preserve the supervisor's authority
to hold brake and require actual gear confirmation.
