# Common Kinematic NMPC actual road control

> 도로 NMPC만 적용했던 11월 8일 기록이다. 이후 [주차 통합](nmpc_parking_control.md)과 [최종 적응 제어](final_nmpc_technical_reference.md)를 검증했다.

Accepted live: **Main Full Mission SUCCESS / PARKED**, 2026-11-08 UTC.
Execution plan: [completed](exec-plans/completed/nmpc_actual_road_control.md).
Road uses Common Kinematic NMPC with fixed initial weights; parking uses the
unchanged ParkingFollower. No adaptive scheduler or comparison controller exists.

## Existing command path and ownership

The audited Stock path is:

```text
Stock MPC + PID (/trajectory_follower)
  → /trajectory_follower/control_cmd [autoware_control_msgs/Control]
  → /vehicle_cmd_gate (AUTO input)
  → /control/command/control_cmd [Control]
  → /autoware_raw_vehicle_cmd_converter
  → /control/command/actuation_cmd [ActuationCommandStamped]
  → /autoware_carla_interface SensorLoop → CARLA VehicleControl
```

Only the existing CARLA interface applies VehicleControl and owns simulation
stepping. No new code ticks the world, destroys ego, or uses parking's control
path for road driving. Autoware source/install files are unchanged.

An explicit NMPC-ready launch statically remaps Stock to
`/project/nmpc/stock/control_cmd` and the external selector heartbeat to
`/project/nmpc/stock/heartbeat`. The independent project `nmpc_road_gate` is the
sole publisher at the gate's original AUTO input and external heartbeat input.
A stopped/disengaged service handshake selects Stock or NMPC proposals from
`/project/nmpc/active/control_cmd`. Stock remains running and observable.

| Mode | Actual road source | NMPC publication |
|---|---|---|
| stock (default) | Stock MPC/PID | none |
| nmpc_shadow | Stock MPC/PID | diagnostics/path only, existing shadow launcher |
| nmpc_active | Common NMPC through exclusive router | road proposals at 10 Hz |
| parking | existing ParkingFollower | road publisher destroyed; zero road proposals |

Live endpoint identities/GIDs/types/QoS are saved at acquisition and restoration.
The final gate is always the only publisher on `/control/command/control_cmd`;
the converter is the only actuation publisher. Stock has one **observation**
publisher and zero selected driving publications during NMPC authority.
The router and NMPC proposal publishers use reliable, volatile depth 1. Original
Stock/gate outputs use reliable transient-local depth 1; the actual gate input,
converter and CARLA consumers are compatible reliable volatile subscriptions.
The legacy transient-local AUTO-topic observer may warn about QoS incompatibility;
it is outside the actual command chain. The initial graph is preserved in
`results/nmpc_active/audit_20261108T151127_065205Z/initial_live_graph.json`.

## NMPC adapter and command mapping

The existing solver/model/weights/ReferenceTrajectory/ProjectionContext are reused
without edits. State is `[X,Y,body yaw,signed v]`, input `[a,front tire delta]`,
dt=.10 s, N=20, 21 states/references, 20 controls, wheelbase 2.8605 m.
Road references still follow `/planning/trajectory → road_reference → project →
reference horizon`. RED stops and the road endpoint are not final parking goals.

| Source | Control field |
|---|---|
| first solver acceleration, m/s² | longitudinal.acceleration |
| next reference velocity, m/s | longitudinal.velocity |
| acceleration minus previous applied acceleration / .1 | defined jerk |
| first solver tire angle, rad, left positive | steering_tire_angle |
| tire angle minus previous applied tire angle / .1 | defined steering_tire_rotation_rate |

The next **reference** speed expresses Autoware motion-start intent. A predicted
next speed near zero can retain Autoware's pause hold, so it is not used for that
field. Acceleration and steering remain the actual solver outputs. All command
stamps are current ROS simulation time; no frame field exists in Control.
Raw actuation uses base_link. Previous input is the latest actual final gate
command, with its receipt time logged. Gate transformation is visible alongside
the solver proposal, measured acceleration/tire angle and raw actuation.

Initial weights remain tracking 4/3/2, input .1/.2, jerk/steering-rate .05/.2,
terminal 8/6/4. Bounds remain a ±1 m/s², tire angle ±.7 rad, steering rate
±.6981317 rad/s, road speed 0…11.11 m/s (core retains signed reverse support).
There is no new optimizer, adaptive weight, hard jerk constraint or weight tuning.

## Vehicle actuator calibration

Stock's original converter has `convert_steer_cmd=false`; CARLA then applies a
minus sign, a .2 s first-order steering lag and speed curve to normalized steer.
The first full attempt exposed oscillation after GREEN restart near 9 m/s.
An audit of installed source and measured final-command/tire-angle data identified
actuator lag; see the audit's `steering_plant_identification.yaml`.

Active runs use the **existing** converter's steer-map feedforward and proportional
feedback, configured only by project `configs/nmpc_actuator.yaml` and
`nmpc_steering_map.csv`. Feedforward gives `measured_angle + .2*commanded_rate`;
P=1 adds `target_angle - measured_angle`, giving nominal
`target_angle + .2*commanded_rate`. I/D outputs are disabled. This approximates
unit effective tire-angle gain in this MKZ road configuration; it is not a new
vehicle controller or NMPC model. Final actuation saturation/nonfinite values
abort and are recorded. Throttle/brake maps and limits are unchanged.

Only the standalone converter process is replaced, while stopped/disengaged with
gate emergency braking. Original argv/parameters, active override, PID and exact
readback/restoration are recorded. No component is hot unloaded. Stock settings
are restored before stopped Stock selection. Parking retains its own original path.

## Safety gating and failure behavior

The unchanged shadow freshness logic checks header **and** monotonic receipt ages:
state .5 s, reference 2 s. Applied command receipt must be younger than .3 s;
solution age must be ≤.1 s. The router independently rejects stale command stamps
(older than .15 s), enforces a .25 s lease, and renews the gate's .3 s heartbeat.
The independent gate repeatedly brakes at -2.4 m/s² if that heartbeat disappears.
Any failed/nonfinite/inconsistent/bound-violating solve, bad projection/identity,
state/reference staleness or ownership conflict stops driving publication and
requests the existing gate emergency stop. No automatic Stock fallback occurs.

Road guards reject reverse below -.1 m/s, |CTE|>.6 m or |yaw error|>.25 rad.
Every actual bounding-box corner must stay within 1.70 m of the surveyed 3.5 m
lane center. Fast straight yaw divergence also aborts above .05 rad when v>7 m/s
and |reference curvature|<.01. Collision and non-GREEN first crossings abort.
The crossing observer latches GREEN passage so later restoration behind ego is
not mistaken for another crossing. Main's original signal validator is unchanged.

A dedicated SingleThreadedExecutor thread serializes ROS callbacks and 10 Hz
solves. CARLA verification RPCs run outside it, preventing observer latency from
blocking /clock and command timestamps. There are no overlapping solves.

## Takeover, release and parking handoff

1. Require fresh stopped/disengaged ego, audit single-owner graph and watchdog.
2. Select NMPC, align stopped steering using the existing steering-reset service;
   temporary false-engage setup publisher is destroyed before Main starts.
3. Replace/read back the active converter configuration; retain gate emergency stop.
4. Existing Main manager owns route/logger/normal engagement. First valid solution
   at measured stop clears emergency braking and starts NMPC road publication.
5. Existing manager performs approach stop and disengagement. NMPC destroys its
   publisher and latches release before parking ownership is acquired.
6. Existing F/R/F/R follower and stop-before-shift/actual-gear confirmation run.
   At completion, restore original converter parameters and stopped Stock selection.

In the accepted run, NMPC takeover was sim 10504.2002 s, release 10559.2502 s,
and parking phase began 10561.8502 s. Handoff measured speed was 2.10e-7 m/s
with 3.75 s stable stop. Parking NMPC publications: **0**; router NMPC count stayed
3974 throughout parking. Ownership conflicts: **0**; restoration succeeded.

## Staged live validation

Start a fresh stack using `bash scripts/run_full_mission_main.sh stack
--controller-mode nmpc_active`, then run `bash scripts/run_nmpc_active.sh --stage A`
and B/C/D/E/FULL in order. Do not start a second stack over an existing ego.
Stages B–FULL require a live PASS of the preceding Road stage with the current
versioned Road source identity and actuator calibration. FULL additionally records
the Full Mission identity. The historical approvals listed below remain available
for replay. Use fresh A–E admissions before starting a new FULL run.
Shadow observation remains available through the existing shadow launcher.

Evidence paths below are under `results/nmpc_active/`:

| Stage | Accepted evidence | Result |
|---|---|---|
| A dry command | A/20261108T163417_859746Z | actual publications 0 |
| B stationary/watchdog | B/20261108T164344_967624Z | displacement 0, independent -2.4 m/s² brake |
| C initial 20 m straight | C/20261108T164423_700957Z | 70/70 solves; stop before first curve; collision 0 |
| D first curve | D/20261108T163819_083213Z | 191/191; CTE max .2237 m; collision 0 |
| E road to before 2413 | E/20261108T163922_475398Z | 209/209; CTE max .2320 m; collision 0 |
| F–L uninterrupted mission | FULL/20261108T165336_025338Z | SUCCESS / PARKED |

Short stages intentionally interrupt Main after measured stop; their Main result
is not Full Mission success. Final acceptance is the uninterrupted mission:
`results/main_full_mission/mission_20261108T165344_576632Z/result.yaml`.

2413 stopped .963 m before the line, held 2 s, then restarted .400 s after GREEN.
Minimum RED line clearance was .915 m; RED violations 0. 2395 passed on GREEN.
Parking Approach stopped, road released, and existing parking completed F/R/F/R.
All three actual gear transitions occurred below .00027 m/s with prior brake 1.0;
confirmation hold was .2 s. Collision 0; gear safety PASS.

Parking error was **.1975 m / .4274°**, minimum measured clearance **.5388 m**.
The yaw differs from the earlier ~.1° Stock-entry run; it is not claimed equal.
Existing parking acceptance passed; parking code/config/speed profile are unchanged
(F/R targets 1.50/1.00 m/s, acceleration/deceleration .60 m/s²).

## Performance and evidence

Accepted NMPC road portion: 551/551 solves/publications, 100% success, 54.95 s,
maximum observed speed 9.164 m/s (configured ceiling unchanged at 11.11).

| Metric | Accepted result |
|---|---:|
| CTE RMSE / max | .09070 / .23474 m |
| yaw RMSE / max | 1.4715 / 3.9990 degrees |
| velocity error RMSE / max | .29861 / 1.18371 m/s |
| solver mean / median / p95 / max | 5.612 / 5.259 / 8.963 / 12.250 ms |
| execution >100 ms / missed cycles | 0 / 0 |
| cycle period mean / max | 100.000 / 107.202 ms |
| process CPU per cycle mean / p95 | 8.931 / 13.035 ms |
| max trajectory receipt / header age | .2763 / 1.1500 s |
| planning stale / NaN / Inf / infeasible | 0 / 0 / 0 / 0 |
| NMPC acceleration RMS | .65938 m/s² |
| NMPC jerk RMS / max | 1.59477 / 24.0000 m/s³ |
| NMPC steering RMS / rate RMS | .05045 rad / .02908 rad/s |
| applied acceleration RMS | .67031 m/s² |
| applied jerk RMS / max | 1.79896 / 29.7798 m/s³ |
| applied steering-rate RMS | .02908 rad/s |

Period overrun means execution duration exceeds 100 ms; scheduling jitter is
reported separately rather than claiming exact 100 ms intervals. CPU is this
process's CPU time, not a whole-system utilization or Stock comparison result.

Five acceleration-jump alarms occurred at speed <.004 m/s during brake hold
release/stop transitions. Moving (> .15 m/s) maximum proposed jerk was 2.781 m/s³.
The old shadow's 12 alarms were audited separately; associations are not proof of
causality because full historical horizons were not recorded. No alarms are hidden.
Applied metrics differentiate sampled final commands using monotonic receipt time:
the existing gate's emergency stamps are wall time, while NMPC stamps are sim time.

The accepted directory contains control.csv, solver.csv, summary.yaml,
validation.yaml, controller_ownership.yaml, converter parameter/readback evidence
and source snapshots. Derived metrics are in
`results/nmpc_active/analysis_20261108T170044_422671Z/analysis.yaml`.
An earlier analysis (165748) used mixed-domain applied stamps and is superseded
for applied-command metrics; raw evidence was never overwritten.

## Regression and protected baseline

Checks are in `results/nmpc_active/checks_20261108T164509_422433Z/`.
Python compile, shell syntax, project_support colcon build, targeted Ruff and
git diff --check pass. Final regression: **458 passed, 2 existing global lint failures, 1 existing skip**
(`regression_accepted.log`). The whole-repository flake8/pep257 failures and
copyright skip remain visible. Bare-root pytest also finds historical evidence
copies and encounters duplicate module collection; canonical roots are
`tests ros2_ws/src/project_support/test`, with no test deletion or new skips.
A pre-existing LaunchContext test leaked AMENT_PREFIX_PATH; it now uses
monkeypatch restoration, without changing planner code.

The initial 550-file hash audit confirms protected core, references, signals,
parking, speed/gear/Hybrid A*, planner/startup implementation and historical
fixtures are unchanged. Existing modified files are limited to launch/mode/HUD
wiring, package entry point and that test isolation fix.

## Failed attempts and known limitations

All failed evidence is retained. Component hot unloading crashed the installed
control container under both executors, so that design was removed. Static
remapping plus the independent router retains the original MT executor.
The first full attempt (162511) had steering oscillation and collision 1 during
abort braking. Converter lag compensation and an earlier divergence guard were
then validated through A–E again. Full 164055 safely aborted after delayed ROS
servicing, and 165035 safely aborted due signal-restoration observer error.
Neither is counted as success; both implementation defects were corrected.

This is a Town05/MKZ road integration with initial weights, approximate actuator
calibration and one final uninterrupted accepted run. It is not a general
high-speed failure-recovery guarantee or final tracking/comfort research result.
The gate retains steering during emergency braking; stages verify stopped watchdog
and bounded road stopping, not every possible high-speed fault. Parking yaw
precision in this run differs from the previous baseline as reported above.

The session recovered only the failed control container using
`scripts/recover_road_control.launch.py`, preserving the original ego/interface/
planning/gate. Recovery launch and the restored standalone converter remain
separate live processes; their recorded PIDs must be stopped alongside the
original stack when it is later shut down. Normal fresh launches own the router;
converter replacement/restoration still has this explicit process-lifecycle limit.

Next step: parking NMPC shadow and staged takeover with the existing gear/stop
supervisor, before alpha/beta scheduling. Neither is implemented here.
