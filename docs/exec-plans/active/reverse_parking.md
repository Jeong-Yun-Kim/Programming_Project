# Reverse Parking Execution Plan

## Goal

Complete the existing Hybrid A* / ParkingFollower infrastructure in CARLA:
forward approach → cusp → stable stop → reverse request → measured gear
confirmation → reverse entry/alignment → stable stop → PARKED. No NMPC or
Stock controller changes. Do not move this plan to completed before all live
acceptance checks pass.

## Current behavior

Inspected root AGENTS.md first. Starting branch: main, HEAD 3dec922.
Pre-existing modifications: README.md, project_support/package.xml and setup.py.
Pre-existing untracked work: AGENTS.md, .archify/, configs/demo_hud.yaml,
docs/demo_hud.md, demo_hud.launch.py, demo_hud*.py, tests/runtime_demo_hud.py,
tests/test_demo_hud.py. Preserve all of these; no remote reset/checkout.

Code findings (before modifications):

1. hybrid_astar_parking.py stores actor-origin `[x,y,body_yaw,direction]`.
   Signed rear-axle primitives already support both directions, seven steering
   choices, 0.8 m primitives. No global smoothing/resampling after search;
   connectors sample at approximately 0.1 m.
2. split_directions starts a segment when sample[3] changes, copies the previous
   pose with the new direction as the shared cusp, drops lone start markers.
3. Full mission uses the realistic scene's inward-facing target. Reverse cost
   is 1.3, switch penalty 2.5, steering cost .15 and change cost .2. Heuristic
   is distance + 1.5*yaw error, weighted by 1.5. First feasible analytic tail
   returns immediately (current direction first); this is not an optimal cost
   comparison. No requirement constrains terminal motion direction.
4. Reverse search is implemented. tests/test_parking.py and the old live
   reverse fixture prove reverse support, not an integrated forward/reverse
   parking maneuver.
5. run_parking.py --reverse-fixture-m spawns an isolated ego a short distance
   beyond the old goal with unchanged body heading, then uses the same planner
   and follower. The old evidence's +1→-1 shift is initial gear selection for
   a reverse-only path, not a forward motion segment followed by a cusp.
6. ParkingFollower starts in BRAKE, waits speed <.08 for .3 s, SHIFT waits actual
   requested gear <.08 for .2 s. These also run after a segment endpoint <.17 m.
   No SHIFT feedback timeout. Final hold can bypass the supervisor when near
   the final goal. Stable final hold uses speed <=.05 for 1 s.
7. Planner/follower goals are CARLA actor origin in ROS coordinates, not rear
   axle or bbox center. Measured rear_offset is internal to propagation and
   tracking; bbox_offset is used for footprint checks.
8. SAT edge_free and swept_path_clearance use body poses, not direction, so
   they cover reverse and cusp rotation without changing yaw semantics.
9. run_parking.Barriers opens/restores only surveyed IDs with ray verification;
   ParkingSurvey builds static and actual parked-actor boxes. ParkingScene
   validates actor settling/drift/collisions. Runner checks live footprints,
   collision sensors, then dense swept clearance for planned/executed poses.

## Root cause / gap

The goal body heading and slot inward axis are coupled: CollisionMap closes
the goal's +longitudinal end. The target (-87.929109,58.954211) body yaw is
-3.135702273890756 rad, pointing into the slot. Genuine backing into the same
open mouth requires an outward body heading, +0.005890379699037 rad. Retaining
inward heading and appending a tiny reverse correction would be artificial.

Proposed explicit alternative: preserve target center, slot polygon, inward
axis, parked actors and approach, but declare a separate reverse maneuver goal
with outward body heading. Never flip sample yaw according to direction.
User clarification requested before adopting this target-heading alternative.

Additional gaps: no path metadata/evidence contract for executed segments and
cusps; completion does not explicitly verify slot containment; physical reverse
distance is not reported; gear timeout and mismatch tests are incomplete.

## Files likely to change

- project_support/hybrid_astar_parking.py: independent slot axis, small metadata
  helper, explicit terminal direction only if necessary.
- project_support/parking_control.py: stop/shift safety and failure handling.
- scripts/run_parking.py: offline replay, explicit maneuver settings, evidence,
  completion validation, live phase publication.
- scripts/run_full_mission_parking.sh / run_npc_validation.py: explicit reverse
  option after earlier stages succeed; preserve existing forward fixture.
- separate reverse configuration; tests/test_parking*.py; parking docs.

## Protected behavior

All original configs/evidence, target geometry, Demo HUD local work, Stock
road controller, Autoware tree, straight/curve routes, NPC bridge, signal
freshness/restoration, logger and control/tick ownership. Planning margin .30 m
and execution margin .10 m in realistic scene remain. No weakened thresholds.

## Implementation stages

1. Record baseline, reproduce offline forward-only path and geometry gap.
2. A: approved explicit reverse target, existing planner, metadata, dense sweep.
3. Supervisor/evidence regressions and package build.
4. B: parking-only live drive after A is collision-free.
5. C: three runs with identical initial conditions; summarize variation.
6. D: existing Stock road drive → safe handoff → reverse parking.
7. E: NPC + signal + road + reverse parking; documentation and acceptance audit.

## Acceptance criteria

- [ ] Realistic slot center/boundary and parked actors preserved; any goal
      heading alternative explicitly documented and accepted.
- [x] Proposed Hybrid A* forward/reverse segments, identifiable cusp, exact goal.
- [x] Proposed entire swept footprint collision-free with positive clearance.
- [ ] Actual forward motion, cusp stop, shift only below .08 m/s after .3 s.
- [ ] Actual reverse gear held .2 s under brake before FOLLOW.
- [ ] Actual reverse physical motion and path tracking.
- [ ] Final position/yaw, speed <=.05, continuous 1 s hold, valid slot footprint.
- [ ] Zero collisions and positive actual swept parked-car clearance.
- [ ] Parking-only repeated three times successfully.
- [ ] Road → parking handoff succeeds.
- [ ] NPC + signal + reverse parking full mission succeeds.
- [x] Focused/regression checks pass, no new existing-feature failure, build passes.
- [ ] Evidence and documentation saved; no historical evidence overwritten.

## Tests

Path: signed primitives, segmentation/shared cusp, goal preservation, body-yaw
semantics, reverse swept-body collision. Supervisor: moving/unstable stop cannot
shift; feedback required; both switch directions; mismatch timeout/failure.
Completion: position/yaw alone, overspeed, short/interrupted hold, collision and
invalid footprint cannot pass. Run focused tests before all repository tests,
Python syntax, affected shell syntax and requested colcon package build.

## Live validation procedure

Inspect existing CARLA/ROS processes and actor inventory before modifying live
state. Prefer existing Epic server. Isolated fixtures require empty server;
never destroy road ego or launch a duplicate interface. Capture fresh result
directories and failures. Validate A before motion; validate B/C before road
handoff; validate D before full NPC mission. Report unavailable prerequisites
honestly and leave plan active if acceptance remains incomplete.

## Evidence paths

New results: results/parking/reverse_validation/<UTC timestamp>/.
Record source/config hashes, exact commands, path metadata, sampled telemetry,
gear request/confirmation and speeds, physical signed motion distances, final
errors/hold, footprint/slot validation, collision events, swept clearance and
separate PARKING_PATH / PARKING_DRIVE / FULL_MISSION statuses.

## Risks / rollback

- Inward goal is unsuitable for true reverse entry: resolve explicitly.
- Search may fail or yield an impractical many-cusp maneuver: investigate
  geometry/configuration, never add artificial direction changes.
- Reverse steering must match measured CARLA motion; stop on sign uncertainty.
- Never bypass feedback, collision, clearance or process ownership failures.
- Roll back only this task's edits, using recorded initial hashes/diff; keep
  pre-existing work and all failure evidence.

## Progress

- 2026-10-11: Read AGENTS.md and required core files, tests, scene configs,
  historical validation and runners. Identified supported reverse primitives
  and inward goal/slot-axis coupling. Target-heading clarification pending.
- Baseline replay: original realistic target selects `[+1]`, length 39.612736 m;
  saved initial diff and 30 protected-file SHA256 hashes under
  `results/parking/reverse_validation/20261011T122716_205814Z/`.
- Direct outward-goal global search failed after 120 s / 18,404 expansions.
  A short aisle setup also failed: the forward turn approached the measured
  wall near x=-75.3. Kept all walls and margins. Extending setup 5 m along the
  aisle allows the original analytic connectors to solve all three stages.
  Stage 1 is approach→surveyed entrance; stage 2 entrance→aisle cusp (same
  forward segment); stage 3 cusp→slot in reverse. No arbitrary out-and-back
  waypoint is inserted. The same-direction via pose does not cause a stop.
- Analytic connector rejected a valid zero tangent due to -1.24e-14 roundoff;
  now clamps only lengths within 1e-8 m of zero, with regression coverage.
- Separate proposed configuration: configs/parking/reverse_candidate_0136.yaml.
  Original target/configs untouched. Explicit outward heading is still pending
  user clarification. No reverse live drive has been authorized by that answer.
- Stage A proposal replay passed from both recorded starts:
  `20261011T123543_360516Z` (39.865365 m forward, 18.646202 m reverse) and
  `20261011T123543_371449Z` (40.476204 m forward, 18.646206 m reverse).
  Both have one cusp and >=0.950781 m conservative parked-car clearance,
  original planning .30 m margin, and final complete footprint in the same slot.
- Safety fixes: final hold cannot bypass gear confirmation; repeated motion
  clears stable-stop timers; BRAKE holds measured actual gear after an
  interrupted shift; no-feedback SHIFT fails after 3 s (new bounded failure,
  not a relaxed stop threshold). Final hold needs .20 m / 4 deg continuously
  for 1 s at <=.05 m/s; pre-existing drift-abort bounds .30 m / 5 deg remain.
- Small metadata layer adds segment IDs, cusp/stop/final flags without changing
  four-column paths or body-yaw semantics. Telemetry now includes signed
  measured/target speed, gear requests/confirmations, actual gear transitions,
  physical forward/reverse distances and per-segment motion. Live runner rejects
  moving/unbraked gear transitions and validates final slot containment.
- Focused checks: 46 passed. Initial unsourced pytest collected no tests due to
  missing Autoware message imports; sourced workspace resolves this. Initial
  sandbox regression: 158 passed / 4 HUD DDS-interface failures. Same host run:
  162 passed, 2 existing deprecation warnings. Final expanded regression pending.
- Requested colcon project_support --symlink-install build passed (2.22 s).
  Environment setup prints four existing missing TensorRT/bevdet package setup
  warnings; no Autoware files modified.
- No existing CARLA/ROS process was running. Started owned Epic CARLA, verified
  empty actor inventory, then existing fixture initialized Town05. Original
  live forward path passed: `20261011T123705_591891Z/result.yaml`; drive NOT_RUN,
  clearance >=0.826976 m, barriers restored, no cleanup errors, no retained actors.
- B/C reverse live and D/E road/NPC integration await the explicit outward-goal
  decision. Full mission defaults remain unchanged. Do not mark complete.
- Final expanded checks: 196 passed, 2 existing pkg_resources/mpl_toolkits
  deprecation warnings; no skips. Includes all tests/ plus parking ownership,
  steering reset and run-conditions tests against the installed interface.
  Focused 46 passed; Python/shell syntax and git diff --check passed.
- Existing realistic FORWARD live regression passed on Epic CARLA:
  `20261011T123801_237575Z/result.yaml`. Position .1970457 m, yaw .645584 deg,
  speed .000015583 m/s, continuous hold 1.000000 s, slot valid, collisions 0,
  conservative executed clearance .7854409 m, barriers restored, cleanup clean.
  Forward distance 38.9601 m; reverse distance 0. This is explicitly NOT a
  reverse parking acceptance run and cannot satisfy B/C.
- Final offline proposal with implementation hashes:
  `20261011T123915_992718Z/result.yaml`. No additional live reverse evidence.
- Protected-file recheck: all 30 initial hashes unchanged. The requested build
  regenerated the tracked colcon dependency marker and latest_build symlink;
  the dependency marker now reflects the user's pre-existing HUD dependencies.
- User requested publishing the current partial work to GitHub. Selected
  immutable evidence copies are indexed under
  `configs/generated/validation/reverse_parking_20261011/evidence_index.yaml`.
  Publish only this task's code/config/tests/docs/evidence; preserve pre-existing
  HUD changes and build artifacts locally. Reverse live remains NOT_RUN and
  this execution plan remains active.
