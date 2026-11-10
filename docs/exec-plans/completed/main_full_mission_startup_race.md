# Main Full Mission startup route/trajectory race

## Scope and protected state

Read root AGENTS.md and inspected `git status` on branch `main` before editing.
Preserve all pre-existing changes, the original completed Main Full Mission plan,
Main/NPC/reverse evidence, speed configuration (11.11 m/s), signal safety, parking
controllers and ReferenceTrajectory. No NMPC or schedulers; no Autoware edits.
Initial status/diff and 1124 file hashes are saved in
`results/startup_race/20261025T064132_270278Z/`.

## Failure evidence and reproduction

Source: `results/main_full_mission/mission_20261025T062049_114194Z/`.
Read result.yaml, coordinator.log, mission/road.log, mission/signals.log,
road_telemetry.csv and signal CSV/YAML. READY wall=1792909256.810939,
ROS=70.650001052; ROUTE wall=1792909266.852827; TRAJECTORY wait
wall=1792909267.153621; validator failure wall=1792909268.960950.
Signal CSV starts at ROS=80.950001206 with a latched UUID, proving premature arm
before the manager accepted a usable new trajectory. At that time telemetry's
trajectory stamp (simulation_time minus trajectory_age_s) was 79.650001186;
it stays unchanged through ROS=83.450001243. Trajectories continued to arrive
from the old planning stream during reset. All 52 telemetry rows are disengaged;
reset settling causes transient vertical motion, so do not call its maximum a
driving speed. Logger saved zero recording rows. Shutdown starts at wall
1792909269.703930, after signal failure; coordinator's EXIT trap sends SIGINT to
its own child process groups. The later tracebacks are cleanup effects.

The failed run did not record route header/receipt times or individual controller
trajectory receipt times; exact callback order cannot be recovered. Reproduce
both stale PRE-ARM failure and fresh-receipt/old-stamp premature arm in controller
tests with explicit ROS/monotonic times. Check installed message and source stamp
semantics before choosing the ordering guard.

## Implementation and acceptance

1. Inspect Autoware stamp propagation and existing manager readiness checks.
2. Add failing controller regression cases, then minimally separate PRE-ARM wait
   from POST-ARM failure. Require READY-era route, both mapped lanes, fresh odom,
   fresh nonempty trajectory received after the route and a compatible ROS stamp.
   Keep global timeout, original 1 s/2 s receipt thresholds and signal checks.
3. Log PRE-ARM transitions and arm timing/UUID evidence without per-tick spam.
4. Compile; focused traffic, main mission, parking/reverse/reference tests; full
   repository regression (baseline 262); build project_support.
5. Inspect existing CARLA/stack without starting duplicates, run the documented
   main mission once if available, collect new timestamped evidence, and audit it.
6. Document actual results and limitations; move this plan only after acceptance.

- [x] Failure timing analyzed and deterministic regression reproduced.
- [x] A/B/G old/missing/stale startup messages wait without arming.
- [x] C only fresh new route/trajectory pair arms with useful diagnostics.
- [x] D/E/F POST-ARM stale/missing odom/trajectory and UUID changes fail.
- [x] Bridge, signal freshness/state, RED stop/GREEN restart/2395 pass and
      restoration remain strict; global timeout still bounds PRE-ARM waiting.
- [x] Focused and full regressions, compilation and ROS package build pass.
- [x] Live main mission passes if available, including F/R/F/R, PARKED and zero
      collisions; record speed, signal, handoff, gear, clearance and final pose.
- [x] Protected file hashes verified; docs/evidence reflect actual behavior.

## Progress

- Original signal suite: 25 passed. New original-code reproduction: 16 failed,
  9 passed, including premature arm on late-delivered old planning stamps and
  immediate PRE-ARM stale failure. Added a further route-receipt-ROS ordering case.
- Runtime change only in the signal controller; all 26 new regressions plus 25
  existing signal tests pass. Main/parking/reverse/reference subset: 142 passed.
- Full suite: 289 passed, no skips (263 existing in current checkout + 26 new).
  Initial sandbox had four known HUD DDS/log permission failures; host rerun
  passed all tests. Existing two dependency warnings and setup-file warnings kept.
- py_compile, diff whitespace check and project_support colcon build passed;
  built controller hash equals source. Initial protected-file audit: 1122 unchanged
  of 1124; only controller and existing signal test fixture changed as intended.
- No CARLA/stack was running (host process list and port 2000 checked); started
  one Epic server and one documented Main stack. Read-only preflight verified
  Town05, synchronous dt .05, one interface, ego 138 stopped/disengaged, bridge
  READY, no conflicting nodes/vehicles. No existing ego/process was replaced.
- Live `mission_20261025T064717_691073Z`: PRE-ARM correctly waited ~6.1 s for
  the trajectory. Route stamp 45.150000672, route receipt ROS 45.300000675,
  trajectory stamp 49.950000744, arm ROS 51.400000765. LOGGER_RECORD, DRIVING,
  engagement and actual acceleration occurred. Then unchanged MainTelemetry
  stopped the run for `Planning trajectory stale during road movement`.
  Stack logs report scenario-selector delays and planning-validator latency.
  This is a real POST-ARM stream error, not the startup race; do not relax it.
  Signals restored, every smoother parameter restored, cleanup errors/collisions
  empty. Keep this aborted evidence separate from any accepted mission.
- Bounded repeat `mission_20261025T064830_367235Z` directly verified the cached
  startup case: old route 45.150000672 ignored after READY 108.100001610; new
  route 118.100001759 with old trajectory 116.850001741 waited; only new trajectory
  118.800001770 (received after route) armed at ROS 119.800001785. No changes
  between attempts. It too accelerated, then the unchanged MainTelemetry stale
  watchdog aborted. Active planning latency is a separate unresolved runtime
  limitation; do not change safety thresholds or expand this fix to Autoware.
- Neither live run reached signal stop/restart, 2395, handoff or parking. Both
  had zero recorded collisions, clean signal restoration and exact smoother
  parameter restoration; no parked actors were spawned. Retain plan in active
  because full mission live SUCCESS remains unfulfilled. The two old successful
  runs are preserved and are not reused as acceptance for this source revision.
- Detailed analysis and honest live limitations:
  [main_full_mission_startup_race.md](../../main_full_mission_startup_race.md).

## Second blocker: active-driving trajectory freshness (2026-10-25)

Continue this plan: the remaining live acceptance is blocked by the downstream
planning freshness issue discovered during the startup fix. Startup source/tests
must remain intact. New evidence starts at
`results/trajectory_stale/20261025T065414_816715Z/`; initial git diff/status and
source/evidence hashes preserve all existing work. No NMPC/schedulers, changes to
NPC/parking/ReferenceTrajectory, Autoware source, speeds or dt/wall step.

Before selecting a fix:

1. Analyze the two post-startup failures and tabulate all available final 10 s of
   telemetry (first run only logged ~2 s; do not invent the missing interval).
2. Discover actual publishers/subscribers and component IDs/remaps on the single
   running ROS stack. Use a read-only, independently spinning stage subscriber
   to distinguish monotonic receipt age from ROS header age and identify the
   first delayed stage before any behavior change.
3. Inspect that stage's installed timestamp/lifecycle implementation read-only;
   audit smoother reload before/after identity, inputs, outputs and parameters.
4. Apply the smallest evidence-supported project fix. Do not increase freshness
   thresholds or hide failures. Preserve failure snapshots including upstream
   timing, route, signals, engagement, speed and component status.
5. Add receipt/header/clock/reset/loss regressions, keep startup tests, run all
   existing tests and required compilation/build checks.
6. Obtain at least one complete live SUCCESS with road/signal/handoff/F/R/F/R,
   PARKED, zero collision and exact restoration, ideally repeat. Only then move
   this combined plan to completed.

- [x] Actual vs false stale classified with receipt/header evidence.
- [x] First delayed stage and compute-cost remedy established by same-source
      stopped A/B measurement: motion velocity median 299.4 → 71.2 ms.
- [x] Smoother lifecycle/remap/override audited; 11.11 m/s maintained.
- [x] Startup-only optimized plugin selection and persistent stale diagnostics;
      no threshold relaxation, algorithm/parameter changes or active hot reload.
- [x] Startup + new timing tests and all regressions pass (98 focused, 310 full;
      colcon C++ total 10; Python compile and project_support build pass).
- [x] Full live road, RED stop/GREEN restart/2395, handoff, F/R/F/R/PARKED pass.
- [x] Collision 0; cleanup/restoration; protected files verified; docs complete.

Second-blocker progress:

- Independent stage probe shows motion velocity output exceeding the selector's
  unchanged 1 s gate, followed by selector/smoother/final publication gaps. Final
  receipt .995 s and header 2.05 s demonstrate actual semantic planning staleness.
  Existing smoother ID 5 and max_vel 4.17 already exhibit it; IDs 5→6→7 and all
  six remaps/parameter readbacks rule out a reload-specific input/output break.
- Added persistent snapshot-before-failure, distinct receipt/header CSV fields,
  corrected motion output observation topic, and independent wall watchdog
  execution during ROS clock pause. Same strict 2 s limits retained.
- Initial focused tests 91; full host regression 303 passed, no skips. Subsequent
  lifecycle/hash/remap regressions bring the focused set to 103. Existing four
  sandbox-only HUD failures and dependency warnings remain recorded.
- Snapshot validation mission `mission_20261025T071343_670370Z` failed at true
  header age 2.000000029 s, receipt .872862 s, engaged ego .918059 m/s. Failure
  diagnostics persisted; cleanup errors/collisions empty; parameters restored.
- Approved comparison builds only out_of_lane and road_user_stop plugins from
  identical read-only sources into project evidence. Original C++ tests pass
  (colcon total 10); 45 source hashes unchanged. Project-local test-header ordering
  corrects a host GoogleTest header/library mismatch; the initial failure is kept.
  No speed/safety module/assertion/algorithm changes. Stopped A/B profiling and
  complete live acceptance were pending at this stage; final results follow below.
  Details: main_full_mission_trajectory_stale.md.
- Stopped hot-unload prototype crashed the original motion container (-11), before
  loading optimized code. Preserved evidence, discarded that lifecycle design,
  restored only the exited planning container with identical configuration/graph
  and kept world/interface/ego 138 intact. Whole owned process shutdown returned 0.
  Final production fix selects the two libraries only at Main stack startup;
  default signal/NPC/Stock environment is unchanged. The running single stack uses
  the recovered container with verified optimized library maps, no duplicate nodes.
- Original/optimized probes show final header median 1.30 → .85 s and motion
  velocity 299.403 → 71.237 ms. Freshness checks remain unchanged. Source/library
  manifest checks prevent using a changed or untested build. Main stack launch
  applies the overlay after shell setup to preserve package precedence.


## Final acceptance (2026-10-25)

- `mission_20261025T073303_094715Z`: SUCCESS, max target/actual 8.723992/8.905550 m/s,
  final header/receipt maxima 1.200000017/.276423 s, RED stop 1.889116 m before line,
  GREEN restart 1.250000019 s, 2395 pass, stable handoff, F/R/F/R/PARKED,
  collision/RED violation/cleanup errors 0. Final parking error .199275 m/.335907 deg.
- `mission_20261025T073850_765021Z`: identical-condition repeat SUCCESS, max target/actual
  8.742529/8.918874 m/s, header/receipt maxima 1.150000018/.258118 s,
  RED stop 1.928802 m, GREEN restart 1.400000021 s, 2395 pass, stable handoff,
  F/R/F/R/PARKED, collision/RED violation/cleanup errors 0. Final error .197521 m/.149262 deg.
- Both source/config/speed records retain 11.11 m/s and .05/.05 s. Measured gear
  changes occur at near-zero speed with brake 1.0; original smoother parameters,
  signals and barriers restore exactly. Second parked pair retained as requested.
- Final host regression 310 passed, focused 98 passed, C++ test-result total 10,
  no skips; Python compile, project_support build and whitespace check passed.
- Final read-only postflight: same world and ego 138, single interface/planner/container,
  bridge READY, stopped/disengaged ego, only its two owned parked vehicles present.
- Initial protected hashes retain startup controller/tests, parking/NPC/reference,
  speeds/configs and all prior captured evidence. Full source audit is stored in
  the diagnostic evidence folder. No Autoware source/install or old completed plan edited.
- Production change uses only startup library selection. Rejected hot-unload crash
  and planning-only recovery are documented honestly; full server/stack restart
  was deliberately avoided to preserve ego. No unsafe hot-reload API remains.
- Acceptance passed; move this combined startup/trajectory plan to completed.
  Analysis: [trajectory stale diagnosis](../../main_full_mission_trajectory_stale.md).
