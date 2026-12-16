# Common Kinematic NMPC Core and ROS2 Shadow Mode

> 초기 관찰 전용 단계의 기록이다. 아래 미구현 항목은 이 단계에 한정하며, 이후 실제 제어와 α·β는 [최종 명세](final_nmpc_technical_reference.md)에 정리했다.

This implements one kinematic optimizer and an opt-in road observer. Stock MPC
and PID continue actual road control; Hybrid A*/ParkingFollower continue parking.
No control mux, takeover, throttle/brake/steering/engage/gear publisher, alpha,
beta, scheduling policy or Fixed-vs-Adaptive experiment is implemented.

## Architecture

```text
/planning/trajectory -> road_reference -> ReferenceTrajectory
                                           |
                                   bounded project/context
                                           |
                                sample_horizon(count=N+1)
                                           |
/localization/kinematic_state --------> common CasADi/IPOPT core
measured acceleration/steering -------> previous input
                                           |
                         JSON status + map Path + CSV diagnostics

Existing Stock / parking control paths execute independently, unchanged.
```

The `project_support.nmpc` package separates model, configuration, weights,
reference consumption, solver types, solver and observation/evidence utilities.
Its optimizer has no ROS imports. `nmpc_shadow_node.py` owns transport and cadence.
The observer never constructs a CARLA client or invokes an ownership service.

## State, input and vehicle model

State `[X, Y, psi, v]` uses map metres, physical body yaw radians and signed
longitudinal m/s. Input `[a, delta]` uses signed m/s² and front tire radians.
Reverse is `v<0`; body yaw is never rotated by pi. Prediction is forward Euler:

```text
X+   = X   + dt*v*cos(psi)
Y+   = Y   + dt*v*sin(psi)
psi+ = psi + dt*v/L*tan(delta)
v+   = v   + dt*a
```

Wheelbase comes from **configs/carla.yaml: 2.8605 m**, matching saved measured
MKZ parking physics (~2.86047 m). The active Autoware launch selects
`sample_vehicle`; its installed vehicle_info.param.yaml instead specifies
**2.79 m**, steering **0.70 rad**. No Autoware configuration is modified.

Both localization and reference use the CARLA actor origin, as documented in
[ReferenceTrajectory](reference_trajectory.md). The requested four-state bicycle
equations applied at this origin are an explicit model approximation: they omit
rear-axle offset, lateral velocity, tire slip and actuator delay. This shadow
validation does not establish the accuracy/safety of actual control.

## dt / N and reference horizon

Default dt=.10 s, N=20 means 2.0 s: x[0..20], reference[0..20], u[0..19].
`sample_horizon(..., count=21)` includes the current projection. The shared API
and all segment, direction, stop/cusp, FinalGoal and goal_in_horizon meanings are
unchanged. The solver validates shape, .1 s intervals and single-segment metadata.
No moving local endpoint is extrapolated. Stopped endpoints hold naturally.

Within a snapshot, `ProjectionContext` bounds progress and prevents repeated
global nearest-point searches. On a new immutable road snapshot, existing
polyline projection associates local heading-compatible geometry with the
previous physical anchor, then `road_reference(start_index=...)` omits obsolete
behind-ego stop tails. Disjoint repeated geometry is rejected as ambiguous.
Every new trajectory identity resets the primal warm start; this is intentionally
conservative for rapidly republished planning snapshots.

## Cost and weights

For each stage:

```text
e_y   = -sin(psi_ref)*(X-X_ref) + cos(psi_ref)*(Y-Y_ref)
e_psi = atan2(sin(psi-psi_ref), cos(psi-psi_ref))
e_v   = v-v_ref
J += q_y*e_y² + q_psi*e_psi² + q_v*e_v²
   + q_a*a² + r_delta*delta²
   + q_jerk*((a-a_prev)/dt)²
   + q_steer_rate*((delta-delta_prev)/dt)²
```

At N, add terminal_y*e_y² + terminal_psi*e_psi² + terminal_v*e_v².
The optional lateral-acceleration effort term is supported but has weight zero.
There is no along-path position cost or hard terminal equality. This stage is
horizon-terminal tracking, not parking precision control.

**Initial engineering weights. Not yet tuned.** Configuration is
`configs/nmpc_shadow.yaml`; numeric weights are outside solver code.

| Weight | Value |
| --- | ---: |
| q_y / q_psi / q_v | 4 / 3 / 2 |
| q_a / r_delta | .1 / .2 |
| q_jerk / q_steer_rate | .05 / .2 |
| q_lateral_accel | 0 |
| terminal_y / terminal_psi / terminal_v | 8 / 6 / 4 |

`NMPCWeights` is frozen and may be injected into each solve via NLP parameters.
There is one solver; a future policy can supply weights without duplicating it.
No current policy interprets alpha or beta, and neither is reported as zero.

## Constraints and provenance

| Constraint | Bound | Source |
| --- | --- | --- |
| Velocity | [-1.00, +11.11] m/s | reverse maneuver cap / Main road ceiling |
| Acceleration | [-1, +1] m/s² | installed Autoware common.param.yaml normal limits |
| Tire steering | ±.70 rad | installed sample_vehicle vehicle_info.param.yaml |
| Tire steering rate | ±.6981317 rad/s (40 deg/s) | minimum of Stock lateral MPC rate tables |

The optimizer restricts future velocity nodes to the current segment's sign.
The measured x[0] retains the full signed bound, including tiny physical rollback
at a road stop; its value is never clamped or fabricated. Steering
rate includes the transition from u_prev to u[0]. Measured initial state is an
equality constraint. Feasibility is checked against dynamics, all variable bounds
and all rate bounds after solving, tolerance 1e-5.

The smoother's path steering-rate envelope is separately 11.5..3.5 deg/s; it is
not the actuator MPC rate table. It remains untouched. These optimization bounds
are not a replacement for collision, freshness, stopping or gear supervision.

## Warm start

Previous x[1..N], x[N] and u[1..N-1], u[N-1] initialize the next solve. No dual
warm-start is assumed. Reset on trajectory/segment change, >5 m localization
jump, nonpositive or >.5 s time gap, previous solve failure, stale/invalid inputs
or road inactivity. The initial equality always uses the current measured state.

u_prev uses fresh `/localization/acceleration` and measured tire steering when
available. Missing components initialize to zero and are explicitly labelled
`zero_initialization`; missing observations/Stock commands remain null/empty.
Predicted controls are never substituted for measured controls.

## Failure semantics

Missing state/reference, invalid reference, stale state/reference, NaN input,
Inf input, infeasible, max iterations, numerical failure, constraint violation
and solver timeout have distinct diagnostics. Failed results reset warm state
and clear the displayed path. There is no fallback controller.

IPOPT uses max_iter=100, tol=1e-6, max_wall_time=.08 s. Its time limit is checked
at solver iteration boundaries, not a hard real-time preemption guarantee.
Elapsed solve >100 ms is independently alarmed. Initial IPOPT construction is
performed before starting the timer and is excluded from solve statistics.

## ROS Shadow Mode and topics

| Direction | Topic | Type / purpose |
| --- | --- | --- |
| Read | /localization/kinematic_state | Odometry, body pose/signed speed |
| Read | /planning/trajectory | Autoware Trajectory, through road_reference |
| Read | /localization/acceleration | AccelWithCovarianceStamped, previous a |
| Read | /vehicle/status/steering_status | SteeringReport, previous delta |
| Read | /control/command/control_cmd | Stock Control, observation only |
| Read | /parking/status | phase/handoff gate |
| Publish | /project/nmpc/shadow/status | std_msgs/String, strict JSON diagnostics |
| Publish | /project/nmpc/shadow/predicted_path | nav_msgs/Path, 21 map poses |

ROS also supplies `/clock` and its normal `/parameter_events`; no application
control publishers or service clients exist. The actual ROS publisher graph is
checked by a regression test, in addition to the static allowlist.

A steady-clock 100 ms timer and SingleThreadedExecutor serialize solves and
keep receipt watchdogs running when simulation pauses. Repeated frozen ROS time
is not solved. Header age uses ROS /clock, receipt age uses monotonic wall time.
Reference limits match Main's separate <=2 s header/receipt limits; state/input
limits are .5 s, and future timestamps beyond .1 s are rejected. These gates
apply even at standstill and never change Main's watchdogs.

Only explicit ROAD_DRIVING enables solving. WAIT_STOP/PARKING/PARKED/failure
latches road inactivity and clears predicted paths. Run a fresh observer process
per mission. Parking's own reference/follower/gear pipeline remains untouched.

## Reproduction

```bash
python3 -m venv --system-site-packages .venv/nmpc
.venv/nmpc/bin/python -m pip install -r requirements-nmpc.txt

# Offline benchmark; thread settings apply only to this child process.
OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 \
  .venv/nmpc/bin/python scripts/validate_nmpc.py --repeats 100

source /opt/ros/humble/setup.bash
source ~/autoware/install/setup.bash
source ros2_ws/install/setup.bash
(cd ros2_ws && colcon build --packages-select project_support --symlink-install)

# Existing Epic CARLA and Main stack, using their documented startup procedure.
bash scripts/run_full_mission_main.sh stack --rviz false
# Separate terminal, before starting the mission:
bash scripts/run_nmpc_shadow.sh
# Equivalent isolated interpreter launch:
ros2 launch project_support nmpc_shadow.launch.py
# Then run the existing unmodified mission in another terminal:
bash scripts/run_full_mission_main.sh mission
```

The shell helper/launch selects the optional venv and limits BLAS threads to one
before NumPy/CasADi imports. The ordinary system Python console entry point needs
CasADi on its import path; use the provided launcher for the isolated install.
No system pip package or ~/autoware file is changed.

Each observer/benchmark creates a new UTC directory, exclusive CSV and metadata
files. On SIGINT/SIGTERM, the observer writes summary.yaml. solver.csv contains
all cycles, failures, input ages, measured/Stock inputs, predicted first input,
tracking errors, trajectory identity, timing, process CPU time and alarms.
Missed cycles count skipped 100 ms timer slots; period jitter >10% and callbacks
over 100 ms are recorded as overruns. Successful and failed solves both enter
timing summaries. Live Main acceptance must be correlated with separate mission
evidence; the observer never declares PARKED from its predictions.

## Offline results

Final focused coverage: **53 tests passed** (51 pure core/adapter cases and two
ROS/publication cases), including actual ROS message adaptation and publisher
isolation. Straight, lateral/heading signs, positive/negative curves,
stop, reverse, yaw wrap, constraints, Euler consistency, 21/20 indexing,
weight injection, warm/reset, invalid inputs and freshness are covered. Forced
IPOPT iteration and wall-time limits exercise actual failure return codes.
Small measured negative speed at a forward stop (and the reverse equivalent)
is retained as x[0], with future sign constraints tested separately.

Final full regression: **407 passed**, comprising the protected 354 cases and
53 new cases; **two pre-existing template lint failures, one pre-existing
copyright skip**, two warnings. No test was removed or newly skipped. The 15 new
Python files pass targeted flake8/pep257. Compilation (including setup.py), shell
syntax, colcon project_support build and git diff --check pass. Existing missing
TensorRT/bevdet setup warnings remain visible. Hash audit confirms the only
pre-existing source edited is setup.py's added console entry; all protected
sources and pre-existing user changes are unchanged.

Final benchmark: **800 solves / 0 failures** on straight, curve, stop and reverse,
100 cold and 100 warm repetitions each. The aggregate excludes the first cold
solve of each warm group (796 samples). Mean **4.94 ms**, median **4.83 ms**,
p95 **7.24 ms**, max **12.25 ms**. Per-case/cold/warm statistics and exact source
hashes are in [offline summary](https://github.com/Jeong-Yun-Kim/Programming_Project_Results/blob/02780b0be41c76a66ccce79612996b9118a84b9a/nmpc_shadow/offline/20261108T140322_641665Z/summary.yaml).
This is repeated synthetic-input timing, not physical controller performance.

## Live results and performance

Validation on 2026-11-08 used Epic CARLA 0.9.16, Town05, physics/wall step .05 s,
the unchanged Main launcher/config and Stock controller. The first complete
mission passed but its initial NMPC implementation failed at stops: applying a
forward-only bound to measured x[0] conflicted with tiny physical rollback.
That trial (575 solves, 63 failures) and exact source copies remain under
`results/nmpc_shadow/live/20261108T135841_572266Z/`; it is not accepted shadow evidence.
Only NMPC's initial-state bound handling was corrected; no measurements, Stock,
signals, reference, parking speed/follower/gear or freshness policy were changed.

The second mission passed **SUCCESS / PARKED**. All live acceptance checks pass
in the [correlated validation](https://github.com/Jeong-Yun-Kim/Programming_Project_Results/blob/02780b0be41c76a66ccce79612996b9118a84b9a/nmpc_shadow/live/20261108T141056_938506Z/analysis/20261108T142053_212763Z/validation.yaml),
using independent [Main result](https://github.com/Jeong-Yun-Kim/Programming_Project_Results/blob/02780b0be41c76a66ccce79612996b9118a84b9a/main_full_mission/mission_20261108T141556_762586Z/result.yaml).
The [shadow summary](https://github.com/Jeong-Yun-Kim/Programming_Project_Results/blob/02780b0be41c76a66ccce79612996b9118a84b9a/nmpc_shadow/live/20261108T141056_938506Z/summary.yaml)
deliberately does not infer mission success itself.

| Measurement | Accepted live result |
| --- | --- |
| All attempted solves, including stationary road preparation | 576/576 successful, 0 failures |
| Engaged Stock road interval | 544/544 successful, 10.00008 Hz wall time |
| All-solve mean / median / p95 / max | 6.29 / 6.02 / 9.24 / 12.28 ms |
| Engaged mean / median / p95 / max | 6.30 / 6.08 / 9.18 / 12.28 ms |
| Engaged callback CPU mean / p95 / max | 8.95 / 12.85 / 15.66 ms |
| Engaged period overruns / missed cycles | 0 / 0 |
| Warm solves in engaged interval | 228/544 |
| Stock command observations in engaged interval | 544/544 |
| Max absolute observed e_y / e_psi / e_v | .4903 m / .07719 rad / 1.5359 m/s |
| Max engaged planning header / receipt age | 1.2000 / .2621 s, both below unchanged 2 s limits |
| 2413 RED stop / GREEN restart | 1.9069 m before line / 1.25 s restart latency |
| 2395 | GREEN pass verified |
| RED violations / collisions | 0 / 0 |
| Parking directions / gear safety | F/R/F/R; three measured stopped shifts, confirmed holds PASS |
| Parking target maxima F/R | 1.50 / 1.00 m/s, original cusp/final profile |
| Parking final position / yaw / speed | .19694 m / .11340 deg / .0000232 m/s |
| Measured conservative swept minimum clearance | .54082 m |

Successful solve coverage includes START acceleration (67 cycles), straight
(219), first curve (86), 2413 RED approach (75), stop (22), GREEN restart (19),
2395 pass (13), and Parking Approach (31). These sets overlap. After handoff,
every observed PARKING/PARKED cycle is NMPC_SHADOW_ROAD_INACTIVE with no solve.
The live publisher graph contains only shadow status/path and the standard
parameter event publisher, and no service clients. Stock/parking retained
ownership. The existing stack and parked ego are retained after validation;
only the validation-owned Shadow process was stopped.

Twelve shadow acceleration-proposal jumps >.5 m/s² were alarmed. No steering-jump,
NaN/Inf, infeasible, constraint violation, timeout or >100 ms solve occurred in
the accepted run. These untuned proposals never reached actuators.

Scope of cadence statistics matters: over the entire node lifetime there were
**seven late timer intervals / 35 missed timer slots**, six while WAIT_START and
one while PARKING, all with road solving inactive. Their cause is not assigned
to the solver. During active road solving there were none. Before engagement,
87 cached trajectory/pose mismatches were rejected as INVALID_REFERENCE during
the existing stopped reset/route startup. No engaged input gap or planning-stale
failure occurred. All raw cycles, including these diagnostics, are retained.

The engaged callback CPU mean corresponds to approximately 9% of one CPU core
per 100 ms period, not system-wide CPU load. This is an observation of one run,
not a controlled CPU-impact comparison. The unchanged Main watchdog independently
confirmed planning freshness. See the [road timing plot](https://github.com/Jeong-Yun-Kim/Programming_Project_Results/blob/02780b0be41c76a66ccce79612996b9118a84b9a/nmpc_shadow/live/20261108T141056_938506Z/analysis/20261108T142053_212763Z/road_shadow_timing.png).

Recompute acceptance without overwriting any existing analysis:

```bash
.venv/nmpc/bin/python scripts/analyze_nmpc_shadow.py \
  results/nmpc_shadow/live/20261108T141056_938506Z \
  results/main_full_mission/mission_20261108T141556_762586Z
```

The audit, baseline/final regression/build/lint logs, parameter provenance and
protection manifest are in `results/nmpc_shadow/20261108T135106_564788Z/`.

## Known limitations and next step

Weights are untuned (including the recorded acceleration-jump alarms), the
actor-origin bicycle model is approximate, and no
collision constraints or actuator lag are modeled. Diagnostics are observations,
not evidence that NMPC outperforms Stock. Fresh snapshot IDs usually cause cold
starts. A hard real-time deadline is not guaranteed by IPOPT's wall-time option.
No parking NMPC, scheduling, command mux or actuator integration is included.
Inactive-period timer delays remain visible in evidence. Tests establish signed
reverse mathematics, not live NMPC reverse tracking or actual vehicle control.

Next step after all shadow acceptance passes: NMPC actual road control integration
as a separately scoped task with explicit safety/ownership design and validation.
