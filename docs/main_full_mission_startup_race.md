# Main Full Mission startup race (2026-10-25)

## Failure analysis

The failed run is
`results/main_full_mission/mission_20261025T062049_114194Z/`.
Its result, coordinator/road/signal logs, signal report/CSV and all 52 road telemetry
rows were inspected without changing them. All telemetry rows have `engaged=False`;
the road logger recorded zero driving rows. The approximately 0.25 m/s target is
an old planning output, not evidence of a changed 11.11 m/s road ceiling.
Reset settling has transient vertical velocity, so the maximum of disengaged
telemetry must not be presented as a driving-speed measurement.

| Event | Wall log time (Unix seconds) | ROS simulation seconds |
| --- | ---: | ---: |
| Signal READY | 1792909256.810939 | 70.650001052 |
| Manager LOGGER_BEGIN | 1792909259.352660 | — |
| STOP / CLEAR / RESET | 1792909259.452799 / 1792909261.652500 / 1792909261.852509 | — |
| NEUTRAL / SETTLE | 1792909262.267356 / 1792909263.753155 | — |
| Manager ROUTE | 1792909266.852827 | not recorded |
| First armed signal sample | 1792909267.130405 | 80.950001206 |
| Manager TRAJECTORY wait | 1792909267.153621 | not recorded |
| Signal FAILED | 1792909268.960950 | last successful sample 82.750001233 |
| Logger shutdown, zero rows | 1792909269.703930 | — |

Telemetry stores `trajectory_age_s = simulation_time - trajectory.header.stamp`.
The first old stamp is 68.000001013, already 5.10 simulation seconds old at the
first telemetry sample. During reset there are additional old-stream outputs.
The last stamp changes to **79.650001186** by ROS 80.800001204 and remains fixed
through ROS 83.450001243. At the first armed signal sample it is already **1.30 s**
old; by the last successful signal sample it is **3.10 s** old. The signal report
has UUID `4354d0e3a9613de9ab9519b694e816b5` and 37 rows before the stale failure.
Thus this run actually **armed prematurely**, then hit the unchanged receipt
watchdog while the manager was still waiting for a new trajectory.

The old controller accepted any cached trajectory with a recent callback, without
checking its relationship to the new route. It also failed immediately on stale
odom/trajectory after seeing a READY-era route, even before arm. Both paths are
reproduced by deterministic tests against the original code. A recently delivered
old plan is distinct from a newly generated plan.

The failed run did not record route header stamps or individual controller receipt
times. Exact callback order and the specific stale stream cannot be recovered
from the combined `Odometry/trajectory stream stale` reason. Telemetry shows the
stuck trajectory; the local code and timing establish the startup defect without
claiming unavailable receipt measurements. New logs distinguish the two streams.

The coordinator's EXIT trap sends SIGINT to its child groups after the signal
process fails. Manager/logger tracebacks occur later and are cleanup effects,
not the initial failure. Signal restoration succeeded (`restoration_errors: []`).

## Arming policy

Only `carla_traffic_light_test_controller.py` changes runtime behavior. No runner,
speed setting, signal sequence, parking controller, NPC bridge, reference contract
or Autoware source changes.

Before `route_uuid` is set, wait until all of these hold:

1. Route header stamp is at/after this run's RED/GREEN READY detection.
2. Odometry receipt is younger than the existing 1 s wall threshold.
3. Trajectory has at least two points and a receipt younger than the existing
   2 s wall threshold.
4. Trajectory callback occurs strictly after the latest route callback.
5. Trajectory ROS stamp is at/after both route request stamp and the ROS time at
   which this controller received the route. A delayed pre-route output cannot
   pass merely because it arrived later.
6. Trajectory ROS age is nonnegative and less than 2 s.
7. Route contains both mapped signal lanelets.

Then, and only then, set `route_uuid`. The original global validation timeout
(420 s from the integrated runner, including READY/startup) still bounds waiting.
No receipt timeout is increased. Missing/stale startup streams wait; after arm,
missing/stale odom/trajectory fail at the original 1 s/2 s receipt thresholds.
Missing route, changed UUID, missing mapped lanes and lost bridge still fail.

Timestamp semantics were checked in the installed workspace's source, read-only:

- `baseline_manager.py` stamps SetRoutePoints with ROS now; after route acceptance
  it independently clears its trajectory and requires a stamp after acceptance
  plus 0.3 s before recording/engaging.
- `autoware_mission_planner_universe/.../mission_planner.cpp` copies request header
  stamp into LaneletRoute (lines 594/616).
- `autoware_behavior_path_planner/.../behavior_path_planner_node.cpp` captures ROS
  time at cycle entry (line 350), applies route updates before planning, then
  assigns the captured stamp to the output path (line 435).
- Path optimizer and motion velocity planner propagate the input header;
  scenario selector publishes that message; velocity smoother's
  `publishTrajectory()` preserves `base_traj_raw_ptr_->header` (line 324).
- Installed `Trajectory.msg` has header/points and **no route UUID**. The association
  is therefore a conservative receipt-and-ROS-time ordering guard, not a UUID
  embedded in the trajectory. Both clocks stay in their own domains: monotonic
  receipts are compared to monotonic receipts; ROS stamps to ROS simulation time.
  CARLA elapsed time and Unix log time are never substituted for ROS stamps.

The CARLA actual-state checks, TrafficLightGroupArray receipt/ROS freshness,
2413 RED overshoot/stable stop/GREEN restart, 2395 GREEN pass, route continuity and
signal restoration code remain unchanged.

## Diagnostics and regression evidence

State transitions log `WAITING_FOR_NEW_ROUTE`, `WAITING_FOR_FRESH_ODOMETRY`,
`WAITING_FOR_FRESH_TRAJECTORY`, `WAITING_FOR_TRAJECTORY_AFTER_ROUTE`,
`WAITING_FOR_MAPPED_SIGNAL_ROUTE`, and `SIGNAL_ROUTE_ARMED`. Identical states do
not log on each 50 ms tick. Arm evidence is also saved as `route_arm` in the signal
YAML: UUID, READY/arm ROS time, both header stamps, route receipt ROS time and both
monotonic wall receipt times.

New evidence directory: `results/startup_race/20261025T064132_270278Z/`.

- Existing traffic tests before changes: **25 passed**.
- Original-code reproduction: **16 failed, 9 passed**; includes stale startup
  failure and accepting old stamps/later-delivered old plans. These are intentional
  red tests; the log is retained. One additional route-receipt-ROS case was then added.
- Signal regression after fix: **51 passed** (25 existing + 26 new).
- Main mission/parking/handoff/reverse/ReferenceTrajectory: **142 passed**.
- Full `tests/` regression: **289 passed, no skips**, with two existing dependency
  deprecation warnings. Current checkout has 263 existing tests plus 26 new tests;
  the earlier completed-plan count of 262 is historical.
- Initial sandbox full run: 285 passed, four HUD failures from DDS/log permissions.
  The entire suite passed when rerun on the host. Both logs are retained.
- Python compilation, `git diff --check`, and
  `colcon build --packages-select project_support --symlink-install` passed.
  Built controller SHA256 matches the source. Existing TensorRT/bevdet setup-file
  warnings remain visible.

## Live validation

**Startup behavior verified live; complete mission SUCCESS not achieved.**
The execution plan remains under `exec-plans/active/` because full live acceptance
did not pass. Do not substitute the two historical successes for this validation.

Initial host checks found no CARLA/stack process or port 2000 listener. Started one
Epic CARLA 0.9.16 server and
`bash scripts/run_full_mission_main.sh stack --rviz false`; the documented stack
loaded Town05 into the empty world. No existing process or ego was replaced.
Read-only preflight confirmed one interface, dt .05, ego 138 stopped/disengaged,
bridge READY, no NPCs/conflicting mission nodes. The interface is the sole owner.

Both attempts used exactly:

```bash
bash scripts/run_full_mission_main.sh mission --keep-parking-scene
```

| Run | Observed startup | Final result |
| --- | --- | --- |
| `mission_20261025T064717_691073Z` | READY → manager STOP/CLEAR/RESET/NEUTRAL/SETTLE/ROUTE/TRAJECTORY → ~6.1 s trajectory wait → arm → LOGGER_RECORD/DRIVING, engaged and accelerated | FAILED: `Planning trajectory stale during road movement` |
| `mission_20261025T064830_367235Z` | Retained old route ignored → new route + old trajectory waits → new trajectory arms → LOGGER_RECORD/DRIVING, engaged and accelerated | FAILED: same active stream error |

First run: route stamp 45.150000672, route receipt ROS 45.300000675, trajectory
stamp 49.950000744, arm ROS 51.400000765; receipt wall times
5547.808347291 → 5553.910915270.

The repeat supplies the missing direct evidence for the original startup race:

- READY ROS **108.100001610**, cached route stamp **45.150000672**:
  `WAITING_FOR_NEW_ROUTE`.
- New route stamp **118.100001759**, observed ROS **118.250001762**;
  cached trajectory stamp **116.850001741**, receipt wall **5620.573166171**
  before route receipt wall **5620.857606598**:
  `WAITING_FOR_TRAJECTORY_AFTER_ROUTE`, no arm or failure.
- New trajectory stamp **118.800001770**, receipt wall **5622.402246673**;
  arm ROS **119.800001785**, UUID `da72eb41577bb448a9f2e941353049dc`.
  Only this pair arms; the later CSV retains the same UUID throughout.

After arm, the latest repeat trajectory stamp stops at **119.550001781**.
Moving telemetry at ROS **121.450001809**, speed **1.025691509 m/s**, has age
**1.900000028 s**; the unchanged MainTelemetry watchdog aborts on the subsequent
stale moving sample. That failing sample is checked before CSV insertion, so
MainTelemetry's peak summary is truncated. Signal CSV observes **1.275618950 m/s**
and the Stock logger **1.232546806 m/s** before interruption; these are partial-run
recorded maxima, not a completed mission's peak. First attempt's corresponding
signal/Stock maxima are .994159052/.960617483 m/s.

The new stack log independently contains scenario-selector delayed-trajectory
warnings (initially 4.2 s, then approximately 1.0–1.05 s against its unchanged 1 s
gate) and planning-validator latency errors. Root cause of that upstream latency
is not established by this fix. No delay threshold, freshness check, planner,
speed, parking or simulation timing was changed to hide it. The two signal
controllers were subsequently INTERRUPTED by coordinator cleanup, rather than
failing their startup arming checks.

No run reached the 2413 stable stop/GREEN restart, 2395 crossing, Parking Approach,
handoff or F/R/F/R/PARKED. All recorded signal samples were fresh; 2413 remained
RED, 2395 GREEN, UUID stayed constant, and minimum recorded RED remaining distance
was 92.279711 m / 91.707102 m. Thus full signal/parking behavior is **not newly
live-verified**. Collision counts are zero up to interruption. Both attempts have
empty cleanup/restoration errors and exact original smoother-parameter restoration.
No parked pair was created. Configured road maximum remains **11.11 m/s**.

`live_summary.json`, the two complete result directories, stack log snapshot,
preflight/postflight and source snapshots/hashes preserve the evidence. A final
protection audit checks 1124 original files: 1122 unchanged; only the intended
controller and existing test fixture differ. Existing Main/NPC/reverse fixtures,
results, completed plans and pre-existing runner/config work are preserved.


## 2026-10-25 trajectory freshness follow-up

The startup fix is preserved. The subsequent active-driving planning-age blocker
is resolved by selecting two tested, identical-source `-O2` planner plugins only
at Main stack startup; no thresholds or speeds changed. Two complete repeated
live missions passed, including signals and F/R/F/R/PARKED with zero collisions.
See [diagnosis, build prerequisite and evidence](main_full_mission_trajectory_stale.md)
and the [completed combined plan](exec-plans/completed/main_full_mission_startup_race.md).
