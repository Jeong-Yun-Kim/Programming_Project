# Common Kinematic NMPC parking control

Status: COMPLETED (2026-11-11 KST). Actual Road + Parking NMPC Full Mission
SUCCESS/PARKED and strict stationary Road release accepted. Started 2026-11-09.
Historical failed trials and earlier ACTIVE decisions below remain preserved.

## Goal
Reuse the verified Common Kinematic NMPC for Hybrid A* parking, first shadow,
then staged actual control, then uninterrupted Main Full Mission.

## Protected baseline
Preserve existing local changes, evidence, road core/integration/router, traffic
signals, startup/freshness fixes, Hybrid A* geometry, target and two parked MKZs,
F/R/F/R sequence, speed/cusp/final profiles, reference semantics, gear safety,
NPC evidence and all Autoware files. No weights or schedulers are changed.
Initial worktree status and hashes are stored in results/nmpc_parking/audit_*.

## Current road NMPC
KinematicNMPC: [X,Y,physical body yaw,signed v], [a,tire delta], dt=.10, N=20,
21 state/reference nodes and 20 input intervals. CasADi/IPOPT; existing fixed
4/3/2, .1/.2, .05/.2 and terminal 8/6/4 weights. Reuse without core edits.

## Current ParkingFollower architecture
scripts/run_parking.py calls ParkingFollower.command, then RosOwner.send.
Follower currently combines tracking and authoritative stop/gear state machine.
Inspect and reuse its supervision rather than create a second gear supervisor.

## Parking ReferenceTrajectory contract
Inspect reference_trajectory.py, reference_adapters.py and parking_speed.py.
Use existing parking_reference and segment-local sample_horizon. Forward v>0,
reverse v<0, stops v=0; body yaw is never rotated. Cusps are stopped shared
poses; only the actual final parking pose is is_final_goal.

## Gear/Stop Supervisor ownership
Existing BRAKE requires speed <.08 m/s for .3 s. SHIFT retains brake and requires
actual selected gear for >=.2 s, with 3 s timeout. Motion is allowed only after
FOLLOW release. Preserve all checks and measured feedback.

## Parking control path
Follower -> /carla/parking/control Float64MultiArray
[throttle,brake,normalized CARLA steer,signed gear]; /carla/parking_mode SetBool
acquires stopped/disengaged ownership. Existing CARLA interface is sole vehicle
writer and tick owner. Audit installed implementation before adapter mapping.

## Shadow architecture
Follower retains actual command. Shared reference and measured signed state feed
Common Core in parallel conceptually (serialized solves); diagnostics never select
gear or publish motion. Record every attempted solve and all four segments.

## Active takeover architecture
Explicit parking_follower / nmpc_parking_shadow / nmpc_parking_active modes.
Only one selected parking command publisher. NMPC [a,delta] passes through a
parking adapter and existing supervisor gate. Segment/gear/ownership changes
invalidate leases and reset warm starts. No automatic follower fallback.

## Reverse semantics
Physical signed longitudinal velocity and physical body heading. Validate
negative v and positive delta produce the expected yaw direction offline and
against actual shadow telemetry before reverse takeover.

## Cusp handling
Horizon is restricted to supervisor-selected segment and ends at its zero-speed
terminal. BRAKE/SHIFT suppress all NMPC movement. Previous segment commands
cannot survive a transition. Stage limits stop before releasing another segment.

## Final-goal handling
Use existing precision profile and fixed terminal weights. Retain physical goal,
velocity/hold/footprint checks. Additional NMPC acceptance requires <=.25 m,
<=1 degree, |v|<=.05 m/s, >=1 s hold and clearance >.50 m.

## Safety aborts
Solver failure, nonfinite values, constraints, stale state/reference/command,
segment/gear mismatch or ownership loss -> invalidate motion, brake, FAILED and
preserve evidence. Collision/freshness/supervisor checks cannot be weakened.

## Staged validation
1. Baseline regression, focused offline tests, compile and ROS build.
2. Full F/R/F/R shadow: 100% successful solves; zero numeric/infeasible/segment/
   gear mismatches; cusp sign/stop and reverse response; p95 <50 ms.
3. A: segment 0 only -> measured stopped cusp.
4. B: segments 0-1 -> measured stopped second cusp.
5. C: segments 0-2 -> measured stopped third cusp.
6. D: full F/R/F/R -> PARKED with physical acceptance.
Every stage requires predecessor PASS; create new timestamped evidence per run.

## Full Mission validation
After D PASS, retain Main road NMPC and its release handshake, acquire parking
only after road publication disappears and stable stop. Verify 2413 RED stop /
GREEN restart, 2395 pass, handoff, F/R/F/R, PARKED, no collision/RED violation/
ownership conflicts/stale publication, and unchanged planning freshness.

## Acceptance criteria
- [x] Common core/config/weights unchanged; reference and supervisor reused.
- [x] Required offline tests and functional regressions pass; compile/build pass.
  Existing global lint failures and existing copyright skip remain reported.
- [x] F/R/F/R shadow and reverse steering PASS.
- [x] Stage A/B/C/D PASS; gear safety, corridor, collision 0.
- [x] Clearance >.50 m; final <=.25 m / 1 degree / .05 m/s; hold >=1 s.
- [x] Parking single owner, command lease, invalidation and safe failure verified.
- [x] Road + Parking NMPC Main Full Mission SUCCESS/PARKED.
- [x] Solver p95 <50 ms, no numeric failures or >100 ms solve overruns.
- [x] Evidence/metrics/docs complete; no planning stale regression.
- [x] Notion project/development/problems/evaluation updated without duplicate pages.
- [x] Strict complete stop before Road release: .05 m/s Main-only tolerance,
  existing 1 s hold retained; final measured release 0.0 m/s after 1.10 s.

## Progress
- 2026-11-11 KST: existing Notion project home, development log, problems and
  evaluation pages updated directly; no duplicate page created. Current completion
  and dated prior-run caveats are separated. Write receipts: results/nmpc_handoff/
  20261110T152058_721373Z/notion_update_receipts.json.
- 2026-11-11 KST: strict handoff and new Full Mission PASS. Final manager fallback
  holds the already measured stop through the existing gate while retaining Road
  ownership; default-off outside Main NMPC. Full acceptance, failures, regression
  and measurement limits are recorded in the completion section below.
- 2026-11-11 local: user approved the existing strict-stop proposal and
  diagnostics-only guard evidence. Audited current Main command construction
  and BaselineManager: the explicit goal_speed_tolerance_mps override wins over
  scenario .15; every odometry sample is checked and the existing 1 s goal hold
  resets on overspeed, invalid geometry, stale/repeated time or sample gaps.
  Apply the two-line Main-only .05 override; leave Stock, shadow and other
  scenarios unchanged. Add rejected-command evidence to the existing router
  status without changing gate decisions or command fields. Road Control has
  no wire lease ID: label any owner-epoch/stamp key diagnostic-only.
  New audit: results/nmpc_handoff/20261110T152058_721373Z. Acceptance: .069/.051
  cannot complete Road; .049/zero require the full existing hold; legacy .15
  and ownership order preserved; actual Full Mission release <=.05, no overlap,
  F/R/F/R PARKED and all existing signal/solver/planning/clearance checks PASS.
  Record high-rate odometry, commands, router diagnostics and graph transitions;
  correlate release/acquire/first motion against their authoritative evidence.
  Only after acceptance update Notion and move this plan to completed.
- Notion directly updated on 2026-11-10 under 개인 / 프로젝트 / 프로그래밍 프로젝트:
  existing project home, 개발 일정 및 진행 기록, 문제점 및 해결방안,
  실험 및 성능 평가. Preserved historical content and dated its older status.
  Development history, rear-axle failure/solution, roundoff rationale, new stage
  results and a single integrated run's metrics are recorded, with the strict
  release-order caveat and ACTIVE plan explicitly retained.
  Main record: https://app.notion.com/p/3d9409e342a981fcb11efdc32e3b7897 .
  API write receipts: integration audit `notion_update_receipts.json`.
- 2026-11-10 new-source shadow/A/B/C/D all PASS. Main Full Mission
  `results/nmpc_active/FULL/20261110T141437_182278Z` is PASS, with
  `results/main_full_mission/mission_20261110T141445_614788Z` SUCCESS/PARKED:
  Road 548/548 and Parking 1144/1144 solves, combined p95 9.21006 ms,
  max 16.10488 ms. 2413 stable RED stop and GREEN restart, 2395 GREEN pass,
  safe exclusive handoff, F/R/F/R and three confirmed gear transitions.
  Final .192294 m/.304169 degree, .00012357 m/s, 1 s hold, .661068 m
  clearance. INVALID_REFERENCE, stale, NaN/Inf, infeasible, collision,
  RED crossing and ownership conflicts all zero. Strict numeric/parking analysis:
  `results/nmpc_integration/20261110T134350_120032Z/analysis_20261110T141913_484121Z/acceptance.yaml`.
- The independent ownership observer exposed a separate handoff boundary:
  the existing road manager uses scenario stopped_speed_mps=.15 and released
  Road at measured .069777 m/s. Its existing gate then reached standstill;
  Parking acquisition followed at 1.22325e-6 m/s with 3.65 s stable stop and
  zero Road publishers. A queued-command/disengagement ordering is consistent
  with one NONSTATIONARY_SETUP_COMMAND guard after release; the rejected
  message itself was not captured. This is not a solver/ownership collision,
  but does not establish the user's stricter complete-stop-before-release order.
  Keep the plan ACTIVE pending that scope decision despite runner SUCCESS.
  A concrete two-line, NMPC-Main-only existing goal_speed_tolerance_mps:=.05
  override proposal is saved, NOT APPLIED. Additional approval requested
  because the current authorization is explicitly roundoff-only.
  `results/nmpc_integration/20261110T134350_120032Z/handoff_guard_audit.yaml`
  and `strict_road_stop_PROPOSAL_NOT_APPLIED.patch` preserve the details.
- 2026-11-10 integration continuation: user explicitly authorized the Road
  reference near-zero roundoff fix only. Initial dirty main worktree, source
  hashes and prior evidence inventory saved under
  `results/nmpc_integration/20261110T134350_120032Z` before edits.
  Audited the unapplied consumer-copy proposal against current source. Prefer
  normalization inside `road_reference`, after finite validation and before
  sign classification/timing, avoiding a deepcopy and preserving source messages.
  Use fixed 64*ulp(1.0) m/s (1.4210854715202004e-14), rather than a threshold
  scaled by the largest trajectory speed. No reusable numerical-zero policy
  exists; the reference interpolation denominator guard serves another purpose.
  Required acceptance before completion: signed ±3e-15/exact zero stop and
  finite solver horizons, unchanged ±.01/±1e-6 motion, invalid-input rejection,
  native timing and local-stop/not-final metadata, GREEN replacement/restart;
  all reference/Road/Parking regressions and full actual test roots; compile,
  build and focused lint. Re-run live shadow/A/B/C/D on the new source identity,
  then Road 2413 sanity and uninterrupted Epic Road+Parking Full Mission.
  Full acceptance includes both NMPC controllers, signal safety, exclusive
  handoff, F/R/F/R and three safe cusps, PARKED <=.25 m/1 degree/.05 m/s,
  >=1 s hold, >.50 m clearance, zero collision/ownership/stale/numeric errors,
  solver p95<50 ms. Preserve every failure and keep this plan ACTIVE unless
  these checks pass. Finally update the existing Notion project development
  record with dated results, failure analysis and repository evidence paths.
- Final Parking report: results/nmpc_parking/report_20261109T150159_830637Z/report.yaml.
  Final suite 516 passed, same two global lint test failures and one copyright
  skip. Focused suite 58 passed. New-file flake8/pep257, Python compilation,
  shell syntax and project_support build pass. Unscoped pytest hit archived-test
  ImportPathMismatch; reran complete actual test roots without removing/skipping
  tests. Protected hash audit: 521 initial files, only the two parking runners
  changed, no missing files. Plan remains ACTIVE because Full Mission failed.
- Full repeat results/nmpc_active/FULL/20261109T145638_161765Z also failed
  before parking: 218 successful solves then the same INVALID_REFERENCE metadata
  rejection, collision zero, safe stop and restored ownership. No further live
  retries without addressing the reproducible cause; Road source stays protected.
- Offline reconstruction of nearby recorded snapshot e8afe9754214f32f5aae
  reproduces rejection: 2.9976e-15 m/s produces duration 5.1300e12 s and .10 s
  interval error .000586 s. A proposed private road-consumer roundoff copy gives
  duration 1.9591 s and SUCCESS, constraint violation 2.84e-14. It retains body
  geometry, normal motion including signed 1e-6 m/s, source message, and rejects
  invalid inputs through existing validation. Reproduction and unapplied patch
  saved in rear_alignment_audit_20261109T135947_530551Z. Explicit Road scope
  approval requested asynchronously; no protected production source changed.
- Current-source D PASS / PARKED: active_full/20261109T144723_338832Z,
  1156/1156 solves, p95 8.5776 ms, max 12.0806 ms; final .16975 m/.23758 deg,
  speed .00010386 m/s, hold 1 s, clearance .66885 m, collision zero.
  Three .300 s stopped holds / .200 s gear confirmations; no cusp overshoot.
  Publication max gap .03060 s, max command age .11263 s; zero conflicts.
- First Full admission stopped before motion because three raw converter
  processes existed. Process cmdline/parent/log evidence identified two owned
  stale converters from earlier failed runs. Exact PIDs 15217/41284 were stopped
  (SIGTERM then SIGKILL); current stack, interface and ego were retained.
- Full run results/nmpc_active/FULL/20261109T145448_661850Z failed safely on
  Road before parking: 216 successes then INVALID_REFERENCE metadata rejection,
  collision zero, safe_stop true, ownership restored. Nearby recorded road
  references contain ~1e-15 nonzero speeds and speed-integrated times >1e12 s,
  consistent with loss of .10 s timing precision. Exact failing reference was
  not captured by the slower Main snapshot logger; this is a diagnostic
  inference, not a proven replay. No protected road/core/reference code changed.
  Same-source Full repeat is in progress; failed evidence remains immutable.
- Async-evidence A/B/C PASS: active_segment0/20261109T144345_953983Z,
  active_segment01/20261109T144446_971719Z,
  active_segment012/20261109T144559_897930Z. A publication max gap 31.0 ms;
  B max gap 30.7 ms, max command age .11701 s, zero >100 ms gaps/conflicts.
  Current B CTE RMS .06970 m, max .19350 m, max corridor .20159 m; reverse
  sign 79/79, all solves/gear safety/collision checks pass.
  Comparison: comparisons/20261109T144611_809245Z/stage_b.yaml.
  D is now running on this exact source before Full Mission admission.
- Async-evidence source 9526d2b5 shadow PASS at shadow/20261109T144005_176112Z:
  1208/1208 solves, p95 8.6402 ms, max 12.9750 ms; final .18544 m/.34326 deg,
  clearance .54137 m, collision zero. Related parking/core regressions 170 pass.
  A/B/C/D/Full Mission chain now uses this source; do not edit admission inputs
  while collecting its acceptance evidence.
- Scheduling trace on the second D failure captured the publication worker in
  filesystem `do_get_write_access` while holding the control-state mutex. Main
  then failed state freshness; collision zero and cleanup stopped safely.
  Evidence: active_full/20261109T143317_473764Z and its d_full_sequence trace.
- Removed synchronous CSV/JSON/progress I/O from both control and lease critical
  paths using a bounded FIFO evidence worker. Overflow/write errors fail the
  run; accepted records are drained on safe-stop cleanup. Disk-stall, overflow
  and write-error tests pass; focused suite now 58 passed. No lease/freshness,
  corridor, solver, weights or GC settings changed.
- Once the existing final 1 s standstill is confirmed, stop active publication
  with full brake before offline swept-clearance/scene analysis; strict final
  acceptance remains mandatory. This prevents analysis work aging a completed
  movement lease. Another current-source shadow/A/B/C/D chain is required.
- First D reached segment 3 with all three safe gear changes and 723/723 solves,
  then a .634 s wall delay invalidated the command lease (solver itself 8.16 ms).
  Collision zero; full-brake cleanup stopped at .0000363 m/s. No threshold was
  relaxed. Evidence: active_full/20261109T142549_278491Z, FAILED and preserved.
- Offline replay with GC/cycle profiling did not reproduce the delay (max cycle
  17.40 ms, longest GC .087 ms). Cause remains unconfirmed. Same-source D retry
  records passive /proc scheduling data; unchanged C PASS admits this retry.
  Sequence: d_full_sequence_20261109T143316_473136Z. No GC/solver/lease changes.
- Stage C active_segment012/20261109T142427_124300Z PASS: 543 successful
  solves, F/R/F with third-cusp stopped cutoff. Full F/R/F/R active is running;
  Full Mission cannot start until D PASS. The same source/core/weights remain.
- Current source 2afb6eae: shadow/20261109T141848_979468Z PASS (1192/1192,
  p95 8.6389 ms), active_segment0/20261109T142212_077767Z PASS (340/340,
  p95 6.9676 ms), active_segment01/20261109T142313_313798Z PASS (462/462,
  p95 7.5085 ms). C follows B PASS; D/Full Mission remain pending.
- Stage B actor-origin aggregate CTE RMS .29578 -> .06735 m, max
  .57462 -> .19158 m; max logged corridor .59960 (then >.60 abort) -> .19905 m.
  Matched first 8.2 s reverse CTE RMS .34995 -> .12906 m. Reverse sign 81/81,
  collision zero, gear safety PASS. Core/model/config/weights identical.
  Comparison: results/nmpc_parking/comparisons/20261109T142453_419771Z/stage_b.yaml.
- Aligned Stage A PASS (active_segment0/20261109T141522_468134Z): 339/339
  solves, p95 7.0116 ms; actor CTE RMS .03013 m, max .10386 m, max corridor
  .10847 m; clearance .77220 m, stop .000710 m/s, collision zero.
  Stage B then failed before planning on immediate barrier-open verification,
  not on NMPC tracking (active_segment01/20261109T141623_227109Z).
- Two observed barrier acknowledgement races justify a bounded wait for the
  existing owner's ticks before declaring open/restore failure. Exact expected
  collision-ray states are unchanged; 3 s timeout still fails, and no helper
  calls world.tick or controls the vehicle. Added async-ack and persistent-fault
  tests plus pre-initialization error reporting; 55 focused tests pass. Source
  change requires another shadow/A/B admission chain. Weights/corridor unchanged.
- Wall-refresh shadow completed 1223/1223 solves and all motion/final checks,
  but existing immediate barrier restore verification failed in cleanup. It is
  retained as FAILED (shadow/20261109T140813_110374Z), not used for admission.
  A separate read-only CARLA collision-ray readback confirmed both barriers
  match their original enabled=true state. Same-source shadow retry follows;
  no barrier safety check or historical result was changed.
- Aligned shadow PASS: 1200/1200, p95 8.7389 ms, max 12.3220 ms; all
  F/R/F/R/cusp/gear checks, collision zero, clearance .52855 m, PARKED.
  Stage A then stopped safely at 22/22 solves because a reused proposal aged
  .15046 s while sim time advanced only .05 s. Max corridor error .00049 m.
  Evidence: active_segment0/20261109T140439_147498Z (failure preserved).
- Added fresh-state recomputation when wall age reaches the unchanged core dt,
  even if sim time has not advanced a whole period. No lease, state freshness,
  model dt, weights or independent gate conditions changed. A regression test
  reproduces the delayed sim tick and verifies a fresh proposal replaces it;
  52 focused tests pass. New source requires shadow replay before Stage A again.
- Approved alignment implementation: both solver inputs use private rear-axle
  coordinates; original projection remains actor-origin with max_distance=.60.
  Prediction output includes rear-axle states and actor-origin inverse states.
  Source of truth is the same live-measured Vehicle / HybridAStar geometry.
  51 focused tests pass; final aligned regression 509 passed, the same two
  global lint failures and existing skip. New-file lint/compile/build pass.
  Audit: results/nmpc_parking/rear_alignment_audit_20261109T135947_530551Z.
  New aligned shadow started at shadow/20261109T140147_332775Z.
- User approved Parking-adapter-only rear-axle conversion on 2026-11-09.
  Convert both measured state and private sampled horizon immediately before
  solve using existing HybridAStar geometry; inverse-transform predictions for
  actor-origin comparison. Preserve global reference and all road/core behavior.
  Explicitly label log coordinate bases and record measured geometry agreement.
  Revalidate offline -> shadow -> A -> B -> C -> D -> Full Mission, with the
  unchanged .60 m actor-origin corridor. B PASS is required before C/D.
  Compare original and corrected model residuals and Stage B metrics.
- Read root AGENTS.md and recorded dirty main worktree before edits.
- Initial regression reproduced: 458 passed, two existing global lint failures,
  one existing copyright skip. Sandboxed DDS failures were rerun on the host.
- Audited installed interface: sole writer, parking service, .75 s watchdog,
  stopped shift guard, steering lag, and 1.2/.8 m/s actual overspeed guard.
- Implemented opt-in reference consumer, measured signed state, warm resets,
  shadow recording, actuator adapter, independent command lease, and stage proofs.
- Added parking-only runner using existing stopped reset procedure and interface;
  Full Mission wiring is gated on active_full PASS. Existing default is unchanged.
- 44 focused tests pass; new-file ament_flake8 passes; compilation, shell syntax
  and project_support build pass. Updated full regression is running.
- First live attempts failed before parking due CARLA SIGSEGV/OOM and an orphaned
  converter detected by the existing graph guard. All evidence is preserved.
  Existing baseline uses Epic quality; Epic retry is stable so far.
- First Epic shadow stopped safely after 311 successful solves / one infeasible:
  measured FL angle .77272 rad exceeded the one-step reachable steering bound.
  FL is the inner wheel in that turn, not the bicycle-equivalent input.
- Added exact Ackermann measurement conversion using both front wheels, without
  clamping or changing the core. Added the inverse conversion for active output,
  using measured front track and wheel limits. Core/weights remain unchanged.
- Diagnostic F/R/F/R shadow: 1196/1196 successes, p95 8.8467 ms, PARKED,
  collision 0, .54587 m clearance, .19955 m/.10242 degree final error. All physical
  and solver checks passed, but its current-source check failed because the
  active-output adapter was updated during that run; it cannot admit takeover.
- Current-source shadow PASS: 1187/1187 solves, p95 14.909 ms (concurrent regression),
  max 44.842 ms, reverse sign agreement 479/480 moving samples, all cusp checks,
  PARKED, collision 0, clearance .54831 m, final .19773 m/.41254 degree.
  Evidence: results/nmpc_parking/shadow/20261109T131657_754771Z/validation.yaml.
- Current full regression: 502 passed, two existing global lint failures, one
  existing skip. Newly added files pass targeted ament_flake8.
- First Stage A stopped on an invalid command lease after 140 successful solves;
  collision zero. Replaced active solver previous-input feedback with the last
  nominal command actually published by the lease worker, as in road active.
  Measured acceleration/steering remain independently recorded. No lease,
  constraints, profiles, weights or supervisor conditions were relaxed.
- Repeated shadow PASS: 1203/1203, p95 8.9671 ms, max 12.9643 ms, reverse
  sign 475/476, clearance .54589 m, final .19422 m/.22531 degree, hold 1 s,
  collision zero. Evidence: shadow/20261109T133827_282488Z/validation.yaml.
- Stage A PASS: 335/335 solves, p95 7.0317 ms, max 8.3952 ms; cusp stop
  .000862 m/s, clearance .60288 m, collision zero, exclusive lease publication.
  Evidence: active_segment0/20261109T134131_354647Z/validation.yaml.
- Stage B FAILED: 421 successful solves, then bounded projection rejected body
  displacement outside the unchanged .60 m corridor in segment 1. Numeric solver
  failures zero; reverse sign 59/59, gear safety and publication checks passed;
  collision zero, clearance .60629 m. Cleanup measured .0000554 m/s with full
  brake. Evidence: active_segment01/20261109T134231_762075Z/validation.yaml.
  Stages C/D and Full Mission were not started after this failure.
- Diagnosis: measured actor-origin lateral velocity is rear_offset*yaw_rate.
  Reverse fitted offset 1.3913 m agrees with measured 1.3886 m; accounting for
  that offset reduces lateral model residual RMS .1781 -> .00473 m/s.
  A private rear-axle state/horizon view, reusing HybridAStar.axle, is an offline
  prototype only. Original ReferenceTrajectory and live input remain unchanged.
  Clarification requested because the task explicitly protects state definition
  and reference semantics; live use awaits the user's scope decision.
- Focused tests including coordinate prototype and diagnostics: 48 passed.
  New-file ament_flake8 and ament_pep257, Python compile, shell syntax and final
  project_support build passed. Fixed diagnostics so a rejection
  before solve cannot repeat the preceding successful solution as a new attempt.
  All failed raw evidence is unchanged. New source changes invalidate previous
  source proofs for future takeover; a new shadow PASS is required after fixes.
- Offline counterfactual replay of Stage B FOLLOW states using the private axle
  view: 407/407 solves, p95 6.6970 ms, max 8.7412 ms. This is not a live result
  or tracking acceptance. Evidence: offline_model_point/20261109T135218_404091Z.
- Final protected-file hash audit found only the two intended existing runner
  edits; no initial source/evidence files were removed. Core, road, reference,
  Hybrid A*, supervisor, speed profile and protected configs are unchanged.
- Final host regression: 506 passed, the same two pre-existing global
  flake8/pep257 failing tests, one pre-existing copyright skip, two warnings.
  The sandbox run additionally failed seven ROS/DDS tests; all seven passed
  when rerun on the host. No tests were deleted or newly skipped.
  Log: audit_20261109T104727_473001Z/regression_final_host.txt.
  Global lint also recursively scans preserved source snapshots under results;
  new snapshots add historical-format findings (including earlier D213 forms).
  They are retained as evidence; the current new source files pass both linters.
- Plan stays ACTIVE. Full Mission Road + Parking NMPC PARKED is not achieved.

### Strict handoff threshold-only live failures (2026-11-11 local)

Two unchanged strict-threshold trials safely aborted at SURVEYED_ROUTE_CORRIDOR:
`results/nmpc_active/FULL/20261110T153302_173066Z` and `results/nmpc_active/FULL/20261110T153704_866478Z`. Both preserved.
Near the Approach zero-speed target, low-speed actuation oscillations reset the
strict one-second hold and forward creep reached the existing route-end corridor
guard. Neither is accepted even though emergency braking subsequently allowed
manager release at near-zero speed. No safety threshold will be weakened.

The user-authorized manager fallback is now necessary: add a default-off final
goal brake-hold request, enabled only by NMPC Main. Once fresh odometry satisfies
all existing final goal criteria including abs(v)<=0.05, request the existing
vehicle-gate stop service while retaining Road ownership. Require successful
acknowledgement and the unchanged continuous one-second strict goal hold before
normal manager disengage/release. No Core, Road adapter, signal, freshness,
parking or supervisor changes. Validate default-off legacy behavior, request
failure/pending states and request→stable hold→release→acquire ordering.

## Strict stationary handoff completed — 2026-11-11 KST

The same Epic CARLA server, ego 138 and vehicle interface completed a new
Road NMPC → Parking NMPC Main Full Mission: **SUCCESS / PARKED**.
Both controllers retain the same fixed-weight Common Kinematic NMPC Core.

### Why the approved threshold-only proposal needed a manager fallback

The original `.15 m/s` scenario tolerance allowed Road release at `.069777 m/s`.
The approved Main-only `.05 m/s` override was applied first and tested live twice.
Both trials safely aborted with `SURVEYED_ROUTE_CORRIDOR`: near the Approach
zero-speed target, low-speed actuation oscillations repeatedly reset the strict
one-second hold, while forward creep reached the existing route-end guard.
The later near-zero releases after emergency abort are **not accepted handoffs**.

Preserved failures:
- `results/nmpc_active/FULL/20261110T153302_173066Z` (593/593 solves).
- `results/nmpc_active/FULL/20261110T153704_866478Z` (643/643 solves).
- Detailed samples: `results/nmpc_handoff/20261110T152058_721373Z/threshold_only_failures.yaml`.

The user-authorized manager fallback is scoped by two Main-only launch overrides:
`goal_speed_tolerance_mps:=0.05` and `goal_brake_hold:=true`.
`goal_brake_hold` defaults to false; Stock/shadow/other scenarios keep their
existing tolerances and completion behavior. Only when fresh odometry meets the
accepted final road goal's position, physical yaw and strict speed criteria does
the manager request the **existing vehicle-gate external stop service**. Road
ownership and its publisher remain active during the brake hold. A successful
service acknowledgement and the unchanged per-odometry continuous goal hold
are required before ordinary manager disengage → Road publisher removal →
Parking acquisition. Speed excursions still reset the hold. No new hold duration,
control publisher, model, solver, adapter, supervisor or signal logic was added.

The NMPC reaches the strict low-speed boundary first; the existing vehicle gate
maintains stationary braking while ownership is still Road. This is explicitly
supervised standstill, rather than a claim that the optimizer alone supplies the
stationary holding brake. At 2413 the final road goal condition is false, so this
handoff-specific manager action does not run.

### Accepted handoff evidence

| Measurement | Accepted run |
| --- | --- |
| Last Road publication measured signed speed | -0.000144775258 m/s |
| Manager release decision speed / hold | 0.000145 m/s / 1.050 s |
| Latest measured speed before Road RELEASED event | 0.000000000 m/s |
| Continuous strict stop before release, passive odometry | 1.100 s |
| Road removal completed by / RELEASED (UTC) | 2026-11-10T15:47:56.532488+00:00 |
| First graph observation of removal (epoch seconds) | 1794325676.550732 |
| Parking acquisition (UTC) | 2026-11-10T15:47:59.031882+00:00 |
| Parking acquisition measured signed speed | -4.72270720309e-08 m/s |
| First Parking movement receipt (UTC) | 2026-11-10T15:48:18.737970+00:00 |
| Command overlap / ownership conflicts | 0 / 0 |

Release and acquisition speeds use the latest preceding passive odometry sample:
receipt ages 8.195 / 3.185 ms.
Maximum stationary sample gap was 0.050 s.
Publisher destruction completes before the authoritative RELEASED event; its exact
internal destruction instruction is not instrumented. First movement time is a
DDS receipt timestamp. The manager's own last sample independently meets .05 m/s.

### Accepted mission metrics (one run only)

| Item | Result |
| --- | --- |
| 2413 RED stop / stable hold / GREEN restart | PASS / 2.000 s / 1.100 s |
| Stop-line distance / minimum during RED | 0.968770 / 0.913094 m |
| 2395 | GREEN pass |
| Parking | F/R/F/R, 3 cusps, gear safety PASS |
| Final position / yaw error | 0.188963 m / 0.284424 deg |
| Final speed / stable hold | 0.000038208 m/s / 1.000 s |
| Minimum clearance / collision | 0.692031 m / 0 |
| Road / Parking solves | 546/546 / 1144/1144 |
| Total / success / failed | 1690 / 1690 / 0 |
| Solve mean / median / p95 / max | 6.743 / 6.834 / 9.197 / 14.884 ms |
| >100 ms solves / Road missed cycles / Parking derived missed cycles | 0 / 0 / 0 |
| INVALID_REFERENCE / stale / NaN / Inf / infeasible | 0 / 0 / 0 / 0 / 0 |
| RED violation / ownership conflict / command overlap | 0 / 0 / 0 |
| Maximum trajectory receipt / header age | 0.277716 / 1.250000 s |

`NONSTATIONARY_SETUP_COMMAND` did not recur in any of the three live trials.
Two offline guard cases reproduce rejection by speed and by nonzero acceleration.
The unchanged guard now records event ROS/wall/monotonic times, measured speed,
owner, command topic/stamp/age, phase, publisher state and the full rejected payload.
Control has no wire lease ID: the logged owner-epoch/stamp key is explicitly a
**diagnostic correlation key**, not a newly introduced command lease. Accepted
run stale commands and rejected setup commands: zero.

### Validation and limits

- 578 passed, 2 pre-existing global flake8/pep257 test failures, 1 existing
  copyright skip. Focused manager/handoff: 61 passed. No new/modified production
  line lint findings; new test flake8/pep257 pass. Python compilation and
  `colcon build --packages-select project_support --symlink-install` pass.
- Source audit: 54 protected files unchanged. Parking predecessor identity
  remains `822dfd4cb64c1d155cb5b3e62efadfcf7af0c5fe45e5f522ac46609a43602b13`;
  earlier Shadow/A/B/C/D proof remains applicable and the latest full parking
  analyzer passes every strict check, including rear axle, signed reverse,
  physical body yaw, segment-limited cusp horizons and gear/lease safety.
- Parking missed cycles are derived from consecutive same-segment FOLLOW solve
  gaps; total Parking computation-cycle duration is not directly instrumented.
- This scoped change uses the existing gate's abrupt stationary brake. The Road
  audit records 14 `LARGE_ACCELERATION_JUMP` advisory events (maximum commanded
  jerk 24.285 m/s³), including stationary gate feedback. These are not solver or
  safety acceptance failures; comfort optimization remains outside this task.
- The accepted configuration has one successful new end-to-end run. The two
  failed threshold-only runs are preserved and excluded from accepted metrics.
- Alpha/beta, Context-Adaptive scheduling and Fixed comparison are unimplemented.

Evidence:
- Full: `results/nmpc_active/FULL/20261110T154634_340244Z`.
- Main: `results/main_full_mission/mission_20261110T154642_987950Z`.
- Parking: `results/main_full_mission/mission_20261110T154642_987950Z/parking/20261110T154652_176172Z`.
- Independent acceptance: `results/nmpc_handoff/20261110T152058_721373Z/attempt_03_20261110T154458_385174Z/analysis_20261110T155042_172193Z/acceptance.yaml`.
- Audit/source diff/tests: `results/nmpc_handoff/20261110T152058_721373Z`.
