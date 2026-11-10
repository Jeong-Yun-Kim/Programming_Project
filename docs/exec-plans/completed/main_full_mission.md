# Main Full Mission

## Goal

Add a separate NPC-free development/demo mission: START → curves → 2413 RED
stop/GREEN restart → 2395 GREEN pass → Parking Approach stop → existing handoff
→ Hybrid A* F/R/F/R → reverse PARKED. No NMPC or alpha/beta schedulers.

## Existing architecture

`run_full_mission_parking.sh` composes the signal controller, Stock road
experiment, and `run_parking.py handoff`. The signal stack includes the original
CARLA interface, sole tick/control owner, and the read-only signal bridge.
`reverse_candidate_0136.yaml` selects the previously verified separate maneuver.
`validate_full_mission_autoware.py` demonstrates reversible component reload.

## Protected behavior

Do not modify NPC runner/validator/bridge, historical results, completed plans,
verified fixtures, Stock/signal/reverse evidence, parking speeds or safety checks.
Never edit `~/autoware`, destroy ego, or add a tick owner. Existing dirty files at
start: parking runner already has the requested grep fix; installed colcon package
metadata and `ros2_ws/log/latest_build` also have user changes. Preserve all three.

## New main mission architecture

Project config + main shell entry point + project-owned mission coordinator.
Reuse signal/parking runners, isolate all output in a new UTC timestamp directory,
snapshot speed parameters and restore on success/failure/interruption. Read-only
telemetry and actor inventory accompany the unchanged signal/parking acceptance.

## Road speed configuration

Single YAML source for max velocity 11.11 m/s and wall step 0.05 s. Inspect actual
installed smoother callback before choosing runtime set or component reload.
Change only max_vel; preserve acceleration, jerk, curvature and steering limits.
Distinguish configured ceiling, trajectory maximum and actual maximum. Investigate
actual maximum <=8 m/s without silently relaxing other limits.

## Traffic signal behavior

Reuse existing 2413 RED/stable stop/GREEN and 2395 GREEN controller, freshness,
front-bumper stop-line checks, route UUID guard and restoration. Live stopping
distance at the new speed is mandatory; no threshold weakening.

## Parking handoff

Existing road disengagement/stable stop/ownership request, measured gear feedback,
three cusps and F/R/F/R physical movement. Existing forward <=0.85 m/s, reverse
<=0.55 m/s profiles, final pose/speed/hold, zero collision and clearance checks.

## Actor inventory requirements

Reject existing moving-NPC fixtures/bridges; spawn no road vehicle. Record vehicle
IDs, roles, poses and speeds throughout road driving. Allow one ego and the two
verified parked MKZs only; inventory must distinguish static environment meshes.
Cleanup must operate only on actors owned by this main run, including retained
parking-scene actors identified by its evidence.

## Implementation plan

1. Inspect installed smoother and existing telemetry/reuse interfaces; reproduce
   READY detection without rg and write focused regression.
2. Add validated config and strict stack/mission/clean argument interface.
3. Add reversible max_vel override, source/config snapshots, inventory and road
   telemetry; reuse existing signal and reverse-parking coordination.
4. Run syntax/compile, focused and repository regressions, ROS package build if
   package code changes; preserve pre-existing failures explicitly.
5. Start/reuse Epic CARLA and one main stack; run the complete mission when
   available, inspect raw evidence and cleanup, document measured limitations.

## Live validation

New `results/main_full_mission/<UTC timestamp>/` per attempt. Record stack startup,
no-NPC inventory, trajectory speeds, 2413 approach/stop/restart, 2395 crossing,
Parking Approach arrival/stable stop, handoff and all parking segments/shifts,
collision/clearance/final pose, restoration and cleanup. Offline tests alone
cannot establish mission completion.

## Acceptance criteria

- [x] Existing NPC implementation/evidence, Stock/signal/reverse fixtures preserved.
- [x] Main stack/mission/clean and keep-scene parsing; no rg runtime dependency.
- [x] No moving NPC/background/fixture/validator; parked pair preserved.
- [x] Physics dt and wall step 0.05; sole original CARLA tick owner.
- [x] Configured max_vel 11.11 reflected in actual trajectory; no Autoware edits.
- [x] Curve/lateral/comfort and signal safety unchanged; original speed restored.
- [x] Trajectory and actual straight speed clearly exceed 4.17; both actual peaks >8.
- [x] 2413 RED stop before line, GREEN restart, 2395 pass, unchanged route UUID.
- [x] Parking Approach stable stop, safe handoff, physical F/R/F/R and 3 shifts.
- [x] PARKED, collision 0, positive clearance, correct final pose/speed/hold.
- [x] Cleanup and signal/component restoration verified.
- [x] Focused, signal, reverse, ReferenceTrajectory and NPC regressions pass.
- [x] New evidence, telemetry summaries and documentation reflect actual results.

## Progress

- 2026-10-25: Read root AGENTS.md, inspected initial dirty state and runner reuse.
  Requested grep fix is already present in user work; preserve and test it.
  No acceptance marked complete before evidence is collected.
- Added project-only config, strict main CLI, max_vel-only reversible component
  reload, inventory/telemetry and isolated evidence paths in reused runners.
- Installed callback probe: set accepted/readback 11.11, but current limit still
  4.170000076; reload changes current limit to 11.109999657. Original configuration
  restored after both early aborted trials; exact full parameter equality checked.
- First aborted trial `mission_20261024T160307_987401Z`: observer mistook manager
  reset/drop settling velocity for engaged driving without a route. Corrected
  with engagement-aware checks; existing signal/parking safety unchanged.
- Second aborted trial `mission_20261024T160406_782870Z`: observer compared CARLA
  elapsed time with ROS GameTime, whose origin is interface startup. Corrected to
  ROS clock for message age and retained both raw clocks in telemetry.
- Regression: initial 112 focused passed. Whole suite 258 passed in normal ROS;
  sandbox-only four HUD failures were ROS logging/DDS permission failures. Added
  high-speed signed reference/HUD, reset-phase and summary-filter regressions.
- Protection audit: 192 tracked NPC/validation/completed-plan files match HEAD.
- `mission_20261024T160513_664423Z` road verified: actual peak 8.890708 m/s,
  trajectory peak 8.723732 m/s, RED stop 1.940430 m before line, no overshoot,
  GREEN restart 2.35 s, 2395 pass, stable approach and physical F/R/F/R parking.
  PARKED with .198261 m / .019836 degree errors, clearance .533519 m, collision 0,
  clean scene/barrier/signal/component restoration and same ego retained.
- Repeat `mission_20261024T161012_655563Z` passed with keep-scene: target 8.725792,
  actual 8.983789, average moving 4.860502 m/s; RED stop 1.895685 m before line,
  restart 1.65 s, 2395 crossing 5.552903 m/s. Handoff stopped for 3.65 s; PARKED
  .199679 m / .352805 degrees, clearance .541296 m, collision 0 and three measured
  stationary gear transitions. Both runs restored every original smoother parameter.
- Cleanup `clean_20261024T161546_812619Z` destroyed recorded IDs 153/155, but its
  immediate CARLA cache was stale. Added wait-only next-frame disappearance check
  (never tick). `clean_20261024T161617_951875Z` and independent audit confirmed both
  absent, same ego 138 retained, and idempotent clean. Unit regression covers delayed
  snapshot disappearance and rejection when removal never becomes observable.
- Final checks: 262 full-suite tests passed; after cleanup/report-only hardening,
  26 focused main tests, py_compile, bash -n and diff whitespace checks passed.
  ROS package source unchanged, so no rebuild. No tests skipped/removed.
- Independent audits passed for both accepted runs: road actor inventory only ego,
  target/actual above the old ceiling on the straight, constant signal UUID/freshness,
  correct reference semantics, measured F/R/F/R segments, stopped confirmed shifts,
  final slot/pose/speed/hold, collisions 0, positive clearance and exact restoration.
- Evidence bundle: `configs/generated/validation/main_full_mission_live_20261024T161213Z/`.
  It separates early failed observer trials, both successful runs, the stale initial
  cleanup snapshot, verified cleanup, tests and final source. Existing protected
  fixtures/plans/NPC sources remain unchanged. CARLA and the original stack remain
  running; no ego destruction. Documentation describes profile-vs-physical parking
  speed overshoot, existing .20 m tolerance and the unchanged smoother constraints.
- All acceptance criteria passed; moved to completed on 2026-10-25 (Asia/Seoul).
