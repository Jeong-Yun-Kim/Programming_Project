# Reverse Parking Execution Plan

## Goal

Complete the existing Hybrid A* / ParkingFollower infrastructure in CARLA:
forward approach → cusp → stable stop → reverse request → measured gear
confirmation → reverse entry/alignment → stable stop → PARKED. No NMPC or
Stock controller changes. Completed 2026-10-11 only after all offline, live,
regression, evidence and documentation acceptance checks passed.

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
User approved this target-heading alternative explicitly on resumption: use it
only in the separate reverse maneuver, preserving all original scene geometry.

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

- [x] Realistic slot center/boundary and parked actors preserved; any goal
      heading alternative explicitly documented and accepted.
- [x] Proposed Hybrid A* forward/reverse segments, identifiable cusp, exact goal.
- [x] Proposed entire swept footprint collision-free with positive clearance.
- [x] Actual forward motion, cusp stop, shift only below .08 m/s after .3 s.
- [x] Actual reverse gear held .2 s under brake before FOLLOW.
- [x] Actual reverse physical motion and path tracking.
- [x] Final position/yaw, speed <=.05, continuous 1 s hold, valid slot footprint.
- [x] Zero collisions and positive actual swept parked-car clearance.
- [x] Parking-only repeated three times successfully.
- [x] Road → parking handoff succeeds.
- [x] NPC + signal + reverse parking full mission succeeds.
- [x] Focused/regression checks pass, no new existing-feature failure, build passes.
- [x] Evidence and documentation saved; no historical evidence overwritten.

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
- Resumed after explicit user approval of outward +0.3375 deg body goal ONLY
  for the separate reverse maneuver. Continue B → C (three identical-start
  repeats) → D (Stock handoff) → E (NPC/signal full mission). Preserve historical
  reports verbatim; earlier pending-approval records describe their original
  time. No threshold/collision relaxation and no completion before all pass.
- Stage B first attempt FAILED before the cusp:
  `results/parking/reverse_validation/20261011T125740_964505Z/result.yaml`.
  Collision with `static.car` at frames 311692/311693, no reverse motion.
  Last logged pose (-74.5593,62.2775,2.81745) closely matches the planned pose,
  so this is not follower corner cutting. Runtime inventory proves CARLA 0.9.16
  has Car/Truck labels and no Vehicles label. ParkingSurvey queried the absent
  legacy Vehicles label and skipped static cars/trucks. The Nissan near
  (-74.5088,65.7852) and truck near (-79.5903,65.7220) were absent from the map.
  New evidence: session_20261011T125652_446304Z/static_collision_inventory.json.
  Halt stage advancement. Correct semantic obstacle coverage, reject the old
  staging maneuver against the complete map, and revalidate Stage A/B with
  unchanged clearance margins and final target/slot geometry.
- Corrected survey includes CARLA 0.9.16 Car/Truck and other solid semantic
  classes; excludes only the measured ego duplicate. Saved complete live map
  separately in configs/parking/reverse_collision_map_20261011.yaml. The old
  Stage A proposal is invalidated by this newly measured obstacle coverage.
  New forward road cusp is (-54.893486,55.0,-1.564906), followed by reverse
  entry from the road. Target and all slot geometry remain unchanged.
- Corrected Stage A: 20261011T130434_657353Z/result.yaml, forward 17.649149 m,
  reverse 37.861913 m, one cusp, exact final pose/valid slot. Conservative swept
  clearance over static cars/trucks and the two scene cars >=.749826 m;
  scene left .894223 m/right .877746 m. Planning .30 m/execution .10 m intact.
  Focused suite: 61 passed. Added regression rejects both the actual failed
  pose and old staging pose, and covers modern semantic labels/ego exclusion.
- Stage B corrected-map retry 20261011T130730_277521Z FAILED on static.sidewalk
  after forward 17.475302 m and reverse 8.077824 m. Actual 1→-1 speed
  .0000491994 m/s; brake held, confirmation .200000003 s. Collision-free
  2D footprint does not certify the 0.15 m curb's 3D traversability. Live
  entrance_surface_inventory.json measures the continuous curb at x=-57.4;
  the original verified forward path crosses obliquely, whereas this reverse
  route crosses almost perpendicular and contacts the sidewalk. Do not lower
  margins, ignore sidewalk contacts or advance to C. Investigate a forward
  entrance with a cusp in the existing aisle gap, using the complete map.
- Complete-map forward entrance→interior aisle cusp searches failed for eight
  measured candidate poses (20–25 s each). An unrestricted inside-lot search
  also failed after 90 s / 10,988 expansions. No steering/margin relaxation.
  Existing analytic connector instead finds an oblique reverse entrance via
  (-62,61,0.785398), keeping the turn across the measured curb. This is a
  same-direction geometric via pose, not an artificial cusp. 2D sweep cannot
  certify curb traversal; only another actual Stage B run can establish it.
- Oblique Stage A: 20261011T131334_088354Z/result.yaml SUCCESS, forward
  17.649149 m/reverse 40.131802 m, one cusp, final slot valid, conservative
  static/scene vehicle clearance >=.393367 m; left/right .874695/.886675 m.
  Goal, slot, .30/.10 m margins and all stop/completion thresholds unchanged.
- Oblique Stage B 20261011T131423_550562Z FAILED: static.sidewalk collision
  count 2, reverse 8.350582 m, last logged pose (-58.882942,61.721401,.134085).
  The same curb remains a physical blocker even with the oblique via pose.
  Stop reverse curb-crossing live attempts. Search an inside-lot multi-point
  heading change after forward entry, without adjusting limits, before any
  further reverse drive. C/D/E remain NOT_RUN. Confirmed gear safety is not a
  successful parking acceptance result.
- Corrected full regression: 198 passed, no skips, 2 existing warnings.
- Root of failed inside-lot searches: the original heading term (1.5*|yaw|)
  under-guides the required 180-degree body turn. In an isolated experiment,
  using measured minimum radius 4.665548*|yaw| found the turn in 964 expansions
  / 3.04 s, with original primitives, .55 rad steering, costs and all margins.
  Applied that heuristic only to the explicit reverse maneuver; legacy default
  remains 1.5. Four real motion segments arise from search: F24.810 m,
  R5.008 m, F5.008 m, R27.007 m. Three cusps execute the necessary inside-lot
  turnaround; they are not arbitrary extra motions. The entrance is forward.
- Added a measured interior bound x<-57.790018 for the complete inflated body
  throughout inside-lot planning, plus an actual reverse-footprint guard in the
  runner. Both observed curb-collision poses are rejected by a new regression.
  No reverse curb crossing remains in the reference. Focused 32 passed and
  requested build passed again. Stage B revalidation follows the final sweep.
- Original inward-target fixture live regression with complete static map:
  20261011T131711_090928Z SUCCESS, position .199359 m/yaw .387146 deg,
  speed .000014038 m/s, stable hold 1 s, collisions 0, actual swept clearance
  .226544 m. The complete map causes its unconstrained legacy search to choose
  [F,R,F] rather than historical forward-only; original fixture/config and
  evidence are unchanged. Do not describe this new run as forward-only.
- Stage B PASSED: 20261011T132136_560803Z. Raw telemetry audit saved as
  session_20261011T125652_446304Z/stage_b_audit.json. F28.737505/R30.858491 m
  physical travel, all four segments execute, three confirmed shifts. Actual
  shift speeds .0000722353/.0000770851/.0000596203 m/s; pre-request stable
  braked stop .40/.35/.40 s; actual feedback held .25 s before throttle.
  Final position .197908349 m, yaw .063659668 deg, speed .000008201 m/s,
  1.000000015 s hold, slot valid, collisions 0, measured swept minimum .562663 m
  (left .929044/right .885559 m). Cleanup clean/barriers restored.
  Freeze code/config and begin three additional identical-start Stage C runs.
  Full regression now 199 passed, no skips, 2 existing warnings. All 88
  protected source/config/historical evidence hashes remain unchanged.
- C run 1 PASSED and independently audited: 20261011T132530_660920Z.
  Same start, config/code, world and deterministic final metrics as B;
  collisions 0. Continue run 2 only after this successful audit.
- C run 2 PASSED and audited: 20261011T132903_944939Z. Same final metrics,
  zero collision, all three gear changes safe. Start the final third repeat.
- C run 3 PASSED: 20261011T133244_550118Z. stage_c_aggregate.json independently
  verifies all three runs, identical source/config/runtime/vehicle/start pose,
  distinct sequential frame ranges, all segments' raw physical travel, every
  brake-held stable stop/request/confirmation, final continuous hold and zero
  collision. Observed spread is zero for final position/yaw/speed, clearance
  and reverse distance. Now enable only explicit maneuver/output arguments in
  the existing mission wrapper and proceed to Stock handoff Stage D.
- D first startup stopped BEFORE road motion: mission_20261011T133715Z,
  signal controller found no 2413 actor. Exact OpenDRIVE SHA256 matches the
  historical map; live inventory contains both expected lights. Five fresh
  client trials prove empty actor cache before first streamed frame, 54 lights
  including 2413/2395 after snapshot_ready. Reuse that existing helper only in
  the signal test controller startup (no new tick owner, no relaxed mapping or
  freshness checks). Stock/interface/bridge sources remain unchanged. Add a
  regression for ordering before signal override and retry D on the same stack.
- D PASSED: mission_20261011T134224Z, parking 20261011T134228_757140Z.
  Road run_016.json reports success/goal_reached/cleanup_success; signal result
  20261011T134226_460563Z is TRAFFIC_SIGNAL_VERIFIED with clean restoration.
  Actual handoff pose (-54.897690,73.369637,-1.564681), speed .000002065 m/s,
  stable 1.25 s. Raw parking audit passes all gear/stop/physical-motion checks:
  reverse 30.870654 m; actual shift speeds .000073022/.000078813/.000099357 m/s.
  Final position .197596 m/yaw .265625 deg/speed .000014681 m/s; collision 0,
  measured swept clearance .558890 m. Interface/Stock/bridge unchanged.
  The logger prints the same ExternalShutdownException during teardown as
  historical runs, after CSV/result/cleanup success; mission process exits 0.
- Now add only the opt-in reverse configuration/evidence contract to the NPC
  mission coordinator. Retain existing NPC/road/signal behavior. Reject wrong
  target/config, missing physical segments or unconfirmed/unsafe actual shifts
  before FULL_MISSION=SUCCESS. Proceed to E only after focused checks pass.
- E coordinator focused/NPC checks: 15 passed. Final full regression in isolated
  ROS domain 89: 209 passed, no skips, 2 existing warnings. Python/shell syntax
  and diff whitespace checks pass. Start E using the SAME stack/road ego;
  the existing road manager performs its normal stopped reset. No duplicate
  interface or NPC bridge and no ego destruction.
- E PASSED with process exit 0: NPC 20261011T135452_498788Z, mission
  mission_20261011T135453Z, parking 20261011T135457_520579Z. NPC bridge,
  slowdown, stable stop, resume and all three background actors' physical
  motion verified; signal 20261011T135455_223235Z TRAFFIC_SIGNAL_VERIFIED with
  no restoration errors. Road run_017 success/goal_reached/cleanup_success.
  Actual handoff (-54.898209,73.436157,-1.564669), speed .000001447 m/s,
  stable 2.50 s. All four parking segments physically executed F29.539675 /
  R30.870956 m. Raw stage_e_audit.json and stage_e_summary.json pass every
  stop, shift, physical-displacement, hold, cleanup and mission check.
- E actual feedback shift speeds .000100643/.000075725/.000062553 m/s;
  previous/current bracket maximum .000263235 m/s. Pre-request braked stop
  .35/.40/.40 s and confirmed actual gear held under brake .25 s before
  throttle. Final position .198949163 m, yaw .121276855 deg, speed
  .000009416 m/s, hold 1.000000015 s, complete slot valid, collisions 0.
  Conservative measured swept vehicle clearance .546112593 m; left/right
  scene MKZ .932705/.890555 m. No threshold or collision relaxation.
- Postflight retains original road ego 219, one Epic server and one existing
  interface, no fixture/NPC actors left. An initial diagnostic assumed the
  wrong executable name and brake=1 after parking ownership release; its
  assertion failed. Code inspection confirms normal release to disengaged
  Stock (observed idle brake .6, gear 1). Corrected read-only diagnostic checks
  that separate idle state. Both diagnostic reports are saved, and actual
  PARKED_HOLD safety still requires the unchanged brake/gear telemetry checks.
- All 88 protected fixture/history/HUD files and eight Stock/interface/bridge
  hashes remain identical. Final regression 209 passed/no skips/two existing
  warnings; requested colcon build and syntax checks passed. No fresh separate
  straight/curve live runs were performed; their automated regressions and
  source preservation passed, alongside actual Stock road/NPC/signal runs.
- Final immutable evidence copies, raw telemetry, maps, plots, images, source
  snapshots and test/build logs are indexed under
  configs/generated/validation/reverse_parking_live_20261011/. Earlier failed
  static-car/curb trials and signal startup are retained and labelled failures.
  Accepted minimum_clearance_m refers to executed swept static/scene vehicle
  clearance; walls/slot retain the independent SAT validation and .10 m margin.
  Updated docs/reverse_parking.md with architecture, commands, per-run results,
  limitations and the future NMPC boundary; no NMPC was implemented.
- Final acceptance: 105 immutable evidence/source copies verified against
  originals and indexed with SHA256; all B/C/D/E raw drive audits and integrated
  mission verdicts pass. Documentation is current. All acceptance boxes are
  checked; move this plan to completed. Preserve the existing running Epic
  server/Stock stack and stopped ego, with all task-owned scene/NPC actors gone.
- Publication check: all 105 staged raw copies match their original SHA256,
  including CSV CRLF/log whitespace. Apply source whitespace checks to authored
  code/config/docs; do not normalize immutable evidence. Only task files are
  staged, excluding pre-existing HUD work and generated build artifacts.
