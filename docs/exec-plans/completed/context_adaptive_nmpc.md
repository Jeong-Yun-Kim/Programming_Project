# Context-Adaptive NMPC execution plan

Status: COMPLETED, 2026-11-11 KST. Live adaptive Main SUCCESS / PARKED and acceptance checks passed. Development frozen for midterm preparation.

## Goal
Implement independent alpha maneuver demand and beta actual-final-goal precision demand above the verified Common Kinematic NMPC, then validate offline → fixed actual/adaptive shadow → adaptive actual Main Road + F/R/F/R Parking. Stop development after acceptance; no comparison experiments, weight optimization, NPC additions or route/parking geometry changes.

## Protected baseline
- Root AGENTS.md read. Initial worktree: modified `ros2_ws/install/project_support/share/colcon-core/packages/project_support` and `ros2_ws/log/latest_build`; preserve both.
- Road evidence `results/nmpc_active/FULL/20261110T154634_340244Z`.
- Main evidence `results/main_full_mission/mission_20261110T154642_987950Z`.
- SUCCESS / PARKED, 1690/1690 solves, p95 9.197 ms, collision/ownership conflict/planning stale/INVALID_REFERENCE 0.
- Strict manager stop → release → acquire and existing gear/stop supervisor remain authoritative. Never alter CARLA tick ownership or destroy ego.

## Current Common NMPC
One KinematicNMPC implementation, CasADi/IPOPT, state [X,Y,psi,v], input [a,delta], dt=.10, N=20 (21 nodes). Preserve dynamics, constraints, references, actuator conversion and authority. Fixed weights remain rollback default. The only objective extension is parameterized beta times actual FinalGoal cost; beta=0 must reproduce the old objective numerically.

## Context definition
Pure Python extraction from the exact ReferenceTrajectory/projection/horizon used by the solver. Signed v and physical yaw preserved. No route position, signal ID or scenario labels in scheduling. Clearance unavailable unless an existing trusted live input can be demonstrated.

## Alpha design
Bounded curvature, speed-change, reverse and cusp components. Analyze protected baseline reference distributions before selecting normalization thresholds. Use a robust horizon statistic, smoothstep normalization and max combination for interpretable monotonic demand. Constant low speed alone has zero demand.

## Beta design
Hard gate: valid bound FinalGoal, matching trajectory/projection/horizon, semantic final segment, goal_in_horizon. Otherwise immediately zero. Ramp on remaining_to_goal, initial 1.50 m start/.50 m full, consistent with existing final slowdown; never activate for road/signals/approach/cusps.

## Weight scheduler
ContextFeatures → ContextScheduler → independent alpha/beta → AdaptiveWeightProvider → existing NMPCWeights. Linear alpha interpolation around the existing alpha=.5 midpoint. Configurable fixed/adaptive mode and fixed-actual plus adaptive-shadow validation.

## Weight bounds
Initial low/high: q_y 3.2/4.8, q_psi 2.4/3.6, q_v 1.8/2.2, q_a .12/.08, r_delta .24/.16, q_jerk .07/.03, q_steer_rate .28/.12. Terminal reference 8/6/4 unchanged. Extra actual-goal position/yaw/velocity 16/12/8. Initial engineering weights, not optimized. Validate finite bounded values and log all active weights.

## Filtering / hysteresis
Configurable faster rise/slower fall alpha filter plus explicit slew bound; validate responsiveness and exit decay. Beta smoothstep only, no lingering filter across a broken hard gate.

## FinalGoal handling
Choose the first horizon node clamped at actual final goal; verify all later nodes hold identical stopped goal. For parking use the existing actor-origin to rear-axle transform for the goal as for solver states. Position cost uses both actual goal coordinates, wrapped physical yaw and target velocity.

## Offline validation
Analyze baseline distributions and replay context. Test constant straight at low/high speed, preview curves, acceleration/deceleration, reverse, cusp approach/exit; beta false gates and ramp; continuity/bounds; old/new numerical solver equivalence with beta=0 and exact alpha midpoint; beta cost activation and unchanged constraints.

## Shadow validation
One real Main mission with fixed Common NMPC actual and adaptive instance of the same core shadow, Road + Parking. Require correct context, beta exactly zero before eligible goal, finite/bounded weights, zero solver failures, p95 <50 ms. Preserve failed attempts.

## Adaptive active validation
After shadow passes, enable adaptive weights on the existing owner. No fallback that masks a failure.

## Road validation
Straight/curves, 2413 RED stop and GREEN restart, 2395 GREEN, Parking Approach. Reference-driven demand only. Max |CTE| <.35 m; inspect yaw/velocity/CTE RMSE against protected baseline as a regression guard, not comparative research.

## Parking validation
F/R/F/R and all three stopped gear-confirmed cusps; no cross-cusp horizon or next-direction commands before confirmation. Final actual-goal beta phase must occur.

## Full Mission
Single uninterrupted adaptive Main START → road/signals → strict handoff → F/R/F/R → SUCCESS / PARKED. New timestamped evidence only.

## HUD diagnostics
Minimal extension to existing read-only HUD: Context-Adaptive NMPC, alpha/beta, solve ms, speed/target/CTE, phase/gear/segment. No control publications or CARLA ticks.

## Performance
Record context.csv, solver.csv, summary.yaml, alpha_beta_timeline.png, weights_timeline.png; source/config hashes; context event statistics; acceleration/jerk/steering/steering-rate RMS and moving max jerk. Solver success ~100%, p95 <50 ms, >100 ms 0.

## Acceptance criteria
- All offline invariants and meaningful solver regressions pass; unchanged prior tests (known global lint failures 2/copyright skip 1 reported separately).
- Python compilation, applicable shell syntax and project_support colcon build pass.
- Shadow PASS before active; adaptive Main SUCCESS / PARKED.
- Collision, RED violation, ownership conflict, INVALID_REFERENCE, planning stale, NaN/Inf, infeasible, solver failures all zero; gear safety PASS.
- Parking position <=.25 m, yaw <=1 degree, minimum clearance >.50 m; Road max |CTE| <.35 m.
- Alpha/beta behavior, weights and clean presentation graphs recorded; HUD updated.
- Existing Notion project home/development/problems/evaluation pages updated directly, no duplicate pages.
- Document command and actual limitations. Only then move this plan to completed; stop further development.

## Progress
- Read root rules and reference semantics; located protected baseline and existing Notion hierarchy.
- Scheduler, existing-core goal term, Road/Parking injection, explicit modes, diagnostics and HUD implemented.
- Protected baseline focused tests: 188 passed. Full regression before latest tests: 613 passed, 2 known global lint failures, 1 copyright skip; host execution required for DDS tests.
- Pre-edit golden solver fixture covers six cases. Same weights/beta=0 objective, states and controls reproduce it within tolerance. Alpha=.5 gives the fixed midpoint.
- Protected-input adaptive parking replay: 1144/1144, p95 7.263 ms, max 15.163 ms, false beta 0, beta max 1. Evidence `results/context_adaptive_nmpc/offline/20261110T183158_967772Z`.
- Reference distribution thresholds and final goal timing documented in `docs/context_adaptive_nmpc.md`. Added .50 s horizon-entry smoothstep because the protected final profile first exposes the goal at .553 m; distance ramp alone would step to nearly one.
- First current-source parking shadow PASS/PARKED: `results/nmpc_parking/shadow/20261110T183408_989135Z`.
- First fixed actual segment 0 failed on existing .150 s command lease (observed .1648 s), despite 68 successful actual solves and collision 0: `results/nmpc_parking/active_segment0/20261110T183638_542807Z`. Preserve failure; do not relax guard.
- Moved the existing bounded asynchronous evidence class unchanged into the common package (compatibility import retained). Context shadow computation/storage now runs in its separate worker. Nonblocking/storage-delay and shadow-failure propagation tests added; 39 scheduler tests and 95 scheduler+parking tests pass.
- All current-source parking admission stages PASS: shadow, segment 0, F/R, F/R/F, F/R/F/R. Attempt `results/context_adaptive_nmpc/active/20261110T183945_454007Z`; final actual fixed core p95 8.133 ms, PARKED, collision 0. Main fixed actual/adaptive shadow now running: `results/context_adaptive_nmpc/shadow/20261110T184902_711180Z`.
- Existing Notion design/development/problems pages updated with actual implementation, progress and failure; final home/evaluation update pending live acceptance. Seven corruption tests verify evidence rejection for false beta, nonfinite values, reference terminal/goal/adaptive weight bounds and filter jumps.
- At the initial implementation checkpoint, Full Mission shadow/actual and final acceptance were pending; subsequent accepted evidence and closure are recorded below.

- First Main shadow safely aborted: `results/context_adaptive_nmpc/shadow/20261110T184902_711180Z`. All 387 actual and shadow solves succeeded; a 194 ms wall callback gap coincided with independent observer DDS receipts arriving in a burst, and the unchanged Road gate rejected a .200 s-old command (limit .150 s). Exact host/DDS cause is not established; `delay_diagnosis.json` preserves timestamps. No collision, no threshold change. Repeating once with identical controller source to test recurrence.

- Second Main shadow PASS: `results/context_adaptive_nmpc/shadow/20261110T185129_942594Z`. SUCCESS/PARKED; adaptive shadow 1686/1686, p95 9.251 ms, max 16.864 ms; actual fixed 1686/1686, p95 9.925 ms. All strict safety/context checks true; false beta 0; road/signal/approach/cusp beta exactly 0, first activation distance .595 m, node 20, beta .021, max 1. Alpha slew and analytical beta ramp violations zero. Maximum sampled beta increment .537 reflects a .212 s reference-time advance in .1 s vehicle time near the slow goal profile; it follows the configured continuous ramp, not a gate discontinuity. Active adaptive Full Mission starting.

## Final acceptance and closure

- Adaptive actual `results/context_adaptive_nmpc/full_mission/20261110T185638_417295Z` PASS, Main SUCCESS / PARKED. Road and Parking adaptive; same Common Core, all expected segments, three stopped/confirmed gear changes, beta active during final FOLLOW.
- 1734/1734 solves, mean/median/p95/max 7.222/7.076/10.726/17.202 ms, failures/overruns/infeasible/NaN/Inf 0.
- Collision/RED violation/ownership conflict/INVALID_REFERENCE/planning stale 0. Strict handoff and all unchanged gear/lease checks PASS.
- Road max |CTE| .251407 m; final parking .191834 m / .018158 deg; clearance .694551 m. Protected-baseline tracking RMSE guard shows no large deterioration; no comparison experiment performed.
- False beta, weight bound, alpha slew, analytical beta ramp and actual injection mismatch counts 0. Road/signal/approach/cusp beta exactly 0. First beta .011543 at .600019 m, node 20; max 1.
- Context/solver CSV, YAML summaries, PNG/SVG timelines generated and visually reviewed. Comfort includes uniform command metrics and original raw measured parking metrics; definitions and oscillation limitations documented.
- Final regression: 628 passed, existing global flake8/pep257 failures 2, copyright skip 1. Changed-line lint errors 0. Python compile 22 files, shell syntax, project_support build PASS. Accepted control/config snapshots 29/29 match current files; protected baseline audit 18/18 unchanged.
- Existing Notion project home/design/development/problems/evaluation updated directly. No duplicate pages. Failed runs retained, host/DDS uncertainty and initial unoptimized weights disclosed.
- HUD live fields/freshness/retained completed-controller identity tested; video polish deferred.
- All required acceptance satisfied. This plan moved to completed only after live acceptance, regressions and Notion updates. STOP DEVELOPMENT FOR MIDTERM; no further comparison/optimization/NPC development.
