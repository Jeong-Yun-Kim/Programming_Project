# Common Kinematic NMPC parking control

Status (2026-11-11 KST): **COMPLETED**. Road NMPC + Parking NMPC Main
Full Mission SUCCESS/PARKED, including strict stationary Road release and
continuous stop hold. The execution plan is
[nmpc_parking_control](exec-plans/completed/nmpc_parking_control.md).
The latest result is below; earlier dated results remain historical evidence.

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

## Architecture

Road retains its existing Common Kinematic NMPC active integration. Parking
imports the same `KinematicNMPC`, configuration loader, weights and horizon
adapter. No model, solver, road integration or weight changes are made.
State is [X,Y,physical body yaw,signed v], input is [a,front tire delta],
dt=.10 s, N=20, with 21 state/reference nodes and 20 control intervals.
Following explicit user approval, the Parking adapter converts ego X/Y and
the private sampled reference X/Y from actor origin to rear axle immediately
before the shared solver call. It reuses `HybridAStar.axle` and live measured
Vehicle geometry; both directions use the same offset and unchanged yaw/v.
Road coordinates and global ReferenceTrajectory remain unchanged.

Prediction evidence contains `states_rear_axle` for the solver and `states`
inverse-transformed with `HybridAStar.origin` for actor-origin comparison.
CSV x/y/reference/error/corridor fields remain actor-origin; model_x/model_y,
model_reference_x/model_reference_y and model_e_y are explicitly rear-axle.
Coordinate labels, rear offset, physical planar rates and both model residuals
are logged. The actor-origin corridor remains exactly .60 m.

## Parking ReferenceTrajectory

`parking_reference` consumes the unchanged Hybrid A* geometry and speed profile.
The runner uses the original continuous representation (`dt=None`); the common
`reference_horizon` samples it at .10 s. `ProjectionContext` restricts progress
to the supervisor-released segment. `sample_horizon` holds its stopped endpoint
instead of crossing to the next direction. Only the actual final goal is marked
`is_final_goal`; a cusp is a shared stopped pose, never a final goal.

## Signed reverse semantics

Signed speed and acceleration are projections of measured CARLA vectors onto
the physical body longitudinal axis in ROS map coordinates. Body yaw is never
rotated for reverse. Tire steering is the bicycle-equivalent angle calculated
from both measured front wheels: tan(delta)=2/(cot(left)+cot(right)). This is an
Ackermann geometry conversion, without constraint clipping. With negative velocity and positive tire angle,
the common model predicts a negative yaw rate. Live sign agreement is a required
shadow acceptance check, not inferred from unit tests.

## Parking command path

Existing path:
`ParkingFollower.command -> RosOwner -> /carla/parking/control -> CARLA interface`.
The message is Float64MultiArray [throttle, brake, normalized CARLA steer, gear].
`/carla/parking_mode` acquires stopped/disengaged parking ownership.

NMPC active path:
`released reference segment -> Common Core -> ParkingActuatorMap -> existing
supervisor gate -> independent lease publisher -> same parking interface`.
The adapter reuses installed CARLA acceleration/brake maps with gear-relative
acceleration (`direction*a`). Steering converts the desired bicycle angle to
the inner Ackermann wheel angle using measured front track and common wheelbase,
then applies `-inner_angle/measured_max_wheel_angle` normalization.
This mapping passed staged physical validation; it does not establish a
calibrated reverse acceleration response.

In active mode, the smoothness/rate baseline is the last nominal [a,delta]
actually published by the lease worker, matching the road command-feedback
contract. Physical acceleration and both tire angles are logged separately.
At a stopped initialization/transition, use zero acceleration and measured tire
steering. Shadow continues to observe physical measured input.

The installed CARLA interface remains the sole VehicleControl writer and
simulation tick owner. Its original .75 s watchdog, stopped gear-change check,
steering lag and overspeed limits remain unchanged. Its actual overspeed limits
are 1.2 m/s forward and .8 m/s reverse, while the protected reference profile
targets remain 1.5/1.0 m/s. No Autoware files are modified.

## Gear Supervisor

The existing ParkingFollower is retained, including its authoritative state
machine and all physical collision/footprint/completion checks. In active mode,
its tracking command is observed and replaced only during a released FOLLOW
cycle. Its BRAKE, SHIFT and PARKED_HOLD commands remain authoritative.
BRAKE needs speed <.08 m/s for .3 s. SHIFT holds brake, requires actual selected
gear for >=.2 s, and has a 3 s timeout. The cycle that releases FOLLOW still
holds brake. NMPC never advances a segment or requests a gear.

## Cusp handling

The consumer keeps the last released segment while the supervisor brakes or
shifts. New segment, gear, phase or ownership resets projection and primal warm
start. Independent publication context changes immediately invalidate the old
command. The stage-0/01/012 tests stop when the existing BRAKE state confirms
standstill at the next cusp, before its SHIFT action requests the next gear.
These tests report STAGED_STOP, not PARKED or Full Mission success.

## Ownership

Modes are `parking_follower`, `nmpc_parking_shadow`, `nmpc_parking_active`.
The default preserves the original follower. Shadow has no actual NMPC output.
Active retains one parking publisher and replaces only its selected movement
source. A steady-clock thread publishes guarded commands independently of
solver/RPC progress; it creates no additional ROS control publisher.
Each proposal binds segment, expected gear, reference identity and a .15 s
lease. State feedback must be <=.25 s old at the gate. Ownership conflict,
expired command, gear mismatch or invalid values latch brake and fail the run.
Solver inputs additionally enforce .5 s state/reference-producer freshness.
The runtime recomputes on a fresh state when either the nominal simulation
period or the same .10 s wall interval elapses. This prevents reuse of an old
proposal when simulation time advances slower than wall time; the .15 s lease
and independent failure latch remain unchanged.
The parking reference is immutable; its owner validates the same plan/scene
throughout the lifecycle. Road planning trajectory age is not a parking input.

Acquisition and active output require zero road NMPC proposal publishers and
exactly one parking publisher. Existing Main road stop/release is preserved.
Actual publication logs record graph counts, ages, segment, phase and gear.
No automatic follower fallback is implemented.

CSV/JSON and progress output use bounded asynchronous evidence queues. A storage
stall cannot hold the lease/control mutex or block command generation; overflow
or write failure fails the run, and accepted records are flushed during stopped
cleanup. This follows a measured filesystem wait in the old synchronous logger.
After the unchanged final 1 s hold is confirmed, active publication ends with
full brake before offline swept-clearance calculation and scene capture. Strict
precision/clearance acceptance still runs before SUCCESS is assigned.

Temporary barrier visibility changes are still verified by the original exact
collision-ray conditions. Because server state can appear on a later frame,
open/restore waits up to 3 s for ticks from the existing interface; this helper
never ticks or controls the world. Persistent mismatches still fail. Earlier
immediate-read failures and subsequent actual-state readback are preserved.

## Shadow validation

The previous accepted parking source identity was
`9526d2b5c8aaa8ba5de82f9fcf25adc114b5bfaa9cc43103cb2a0303d7e02923`.
Its shadow passed at `shadow/20261109T144005_176112Z`: 1208/1208 solves,
mean 6.2843 ms, median 6.3801 ms, p95 8.6402 ms, max 12.9750 ms.
All F/R/F/R, cusp, reverse sign, final and zero-actual-NMPC-output checks passed.
Earlier diagnostic versions and their failures below remain preserved.

Historical replay is explicitly separate from live shadow. The first replay of
the accepted 2026-11-08 parking telemetry made 1,165 attempts: 1,121 succeeded
and 44 were infeasible. Historical telemetry contains commanded normalized
steering, not actual tire angle. Its substituted previous-input source is
labelled in the evidence; this result is **not** shadow acceptance.

Initial live attempts did not reach parking: a Low/offscreen server crashed
with SIGSEGV; a restarted server was killed by the kernel OOM killer; a further
Low-resolution attempt also crashed. An orphan converter from the first crash
was detected by the existing ownership guard and removed by its recorded PID.
All attempts remain preserved. Existing successful validation used Epic quality;
the Epic server now runs successfully. The first live shadow stopped safely
after 311 successful solves / one infeasible: measured FL .77272 rad exceeded
the one-step reachable input bound. A single inner wheel angle differs from
the bicycle angle. Neither measurements nor core constraints were clamped.

Using both measured front wheels, diagnostic F/R/F/R shadow completed 1,196/1,196
solves, p95 8.8467 ms, collision zero and PARKED. Its source check failed because
the active-output adapter changed during that run, so it cannot admit takeover.
The subsequent current-source run **passed every shadow acceptance check**:
`results/nmpc_parking/shadow/20261109T131657_754771Z/validation.yaml`.
It includes F/R/F/R, three cusp/gear checks, reverse yaw-sign validation and zero
actual NMPC output. After the active previous-command feedback correction, a
fresh shadow PASS is recorded at
`results/nmpc_parking/shadow/20261109T133827_282488Z/validation.yaml`:
1203/1203 solves, p95 8.9671 ms, max 12.9643 ms; reverse sign 475/476;
clearance .54589 m, final position .19422 m, yaw .22531 degree, hold 1 s,
collision zero. This validates shadow with the follower as actual controller.

## Staged active validation

The final source passed every stage in order (paths under `results/nmpc_parking`):

| Stage | Evidence | Solves | Outcome |
| --- | --- | ---: | --- |
| A / F | `active_segment0/20261109T144345_953983Z` | 341 | STAGED_STOP / PASS |
| B / F/R | `active_segment01/20261109T144446_971719Z` | 456 | STAGED_STOP / PASS |
| C / F/R/F | `active_segment012/20261109T144559_897930Z` | 542 | STAGED_STOP / PASS |
| D / F/R/F/R | `active_full/20261109T144723_338832Z` | 1156 | PARKED / PASS |

The before/after comparison is
`comparisons/20261109T144611_809245Z/stage_b.yaml`. On the identical .60 m
actor-origin corridor, B CTE RMS improved from .29578 to .06970 m, maximum
CTE from .57462 to .19350 m, and maximum logged corridor error from .59960 m
(followed by >.60 m abort) to .20159 m. Matched first 8.2 s reverse CTE RMS
improved from .34995 to .13116 m. B reverse sign was 79/79; solver, collision,
gear, lease and ownership checks all passed. No weights or corridor tuning.
B yaw RMS/max improved from 4.9392/10.6015 to 1.9694/7.0366 degrees;
velocity RMS .70474 to .68587 m/s. On the aligned reverse samples, lateral
model residual RMS is .16846 m/s at actor origin versus .005570 m/s at rear
axle; planar residual RMS .17999 versus .06364 m/s. The live geometry source
and adapter both use rear offset 1.3886274 m, matching the earlier measured
1.3886288 m within .00000135 m. No offset tuning or reverse sign flip.
The comparison records model residuals, measured/adapter offset, and unchanged
core/model/config hashes. Logging and wall-fresh recomputation were also fixed
during development, so this is staged evidence, not a randomized ablation.

D final position .16975 m, yaw .23758 degree, speed .00010386 m/s, stable hold
1.000 s, minimum clearance .66885 m, collision zero. Three stop holds were
.300 s and gear confirmation holds .200 s; all measured stop speeds <.001 m/s.
Overshoot beyond each cusp was zero. Body CTE RMS .07295 m / max .25466 m;
yaw RMS 2.1066 degrees / max 8.3283 degrees; velocity RMS .63141 m/s.
Solver p95 8.5776 ms, max 12.0806 ms, zero failures or 100 ms overruns.
Publication max gap .03060 s, max applied command age .11263 s, conflicts zero.

The following paragraphs document earlier failed or superseded source versions.

Stage A passed at
`results/nmpc_parking/active_segment0/20261109T134131_354647Z/validation.yaml`:
335/335 solves, p95 7.0317 ms, max 8.3952 ms; cusp speed .000862 m/s;
clearance .60288 m, collision zero and exclusive lease publication.

Stage B failed at
`results/nmpc_parking/active_segment01/20261109T134231_762075Z/validation.yaml`.
After 421 successful solves, the unchanged .60 m body-position corridor guard
rejected segment 1 tracking. There was no solver infeasibility, gear mismatch,
lease/ownership conflict or collision. Reverse yaw-sign agreement was 59/59.
The runner braked to .0000554 m/s before releasing ownership; minimum clearance
was .60629 m. Stage C/D and Full Mission were not started.

Measured actor-origin lateral velocity fits rear_offset*yaw_rate: the reverse
fitted offset is 1.3913 m versus measured 1.3886 m. Correcting for that offset
reduces lateral model residual RMS from .1781 to .00473 m/s. This supports a
model/reference-point mismatch as the cause of reverse position drift despite
small yaw error. The user subsequently approved the adapter-only conversion.
`nmpc/parking_coordinates.py` now supplies the private model state/horizon view
and inverse prediction mapping. The original reference, road, solver, model,
weights and supervisor remain unchanged. New shadow and all staged validations
are required for this source version before Full Mission acceptance.

Offline counterfactual replay with that private model-point view solved all
407 recorded FOLLOW inputs (p95 6.6970 ms, max 8.7412 ms). It cannot establish
closed-loop tracking or live acceptance. Evidence is separate under
`results/nmpc_parking/offline_model_point/20261109T135218_404091Z`.

Run on an existing single-interface Town05 stack:

```bash
bash scripts/run_nmpc_parking.sh --stage shadow
bash scripts/run_nmpc_parking.sh --stage active_segment0 --prerequisite SHADOW/validation.yaml
bash scripts/run_nmpc_parking.sh --stage active_segment01 --prerequisite STAGE_A/validation.yaml
bash scripts/run_nmpc_parking.sh --stage active_segment012 --prerequisite STAGE_B/validation.yaml
bash scripts/run_nmpc_parking.sh --stage active_full --prerequisite STAGE_C/validation.yaml
```

Each command creates an exclusive UTC directory under `results/nmpc_parking`.
The debug runner confirms standstill/disengagement before resetting the existing
ego to the preserved measured handoff pose, following the existing manager's
reset procedure. It never ticks the world or applies VehicleControl. It refuses
unknown/retained actors and competing publishers. Prerequisite PASS must match
the current source/config identity; unit tests cannot generate live PASS.

## Full Mission

Only after active_full PASS:

```bash
PARKING_CONTROLLER_MODE=nmpc_parking_active \
PARKING_NMPC_PREREQUISITE=ACTIVE_FULL/validation.yaml \
bash scripts/run_nmpc_active.sh --stage FULL
```

The existing road runner and Main coordinator remain unchanged. Parking handoff
requires an active_full proof. Main's signal, startup and planning freshness
validation remain in force. New results and strict release-order caveat follow below.

Two current-source Full attempts failed before parking takeover:
`results/nmpc_active/FULL/20261109T145448_661850Z` (216/217 solves) and
`results/nmpc_active/FULL/20261109T145638_161765Z` (218/219 solves).
Both rejected `INVALID_REFERENCE: Inconsistent segment, timing or state metadata`
near the 2413 RED stop, stopped safely with collision zero and restored ownership.
No road/core/reference source was changed. Neither run is an accepted mission.

A nearby recorded road snapshot contains a 2.9976e-15 m/s speed followed by
zero. Its existing speed-integrated duration becomes 5.1300e12 s, and sampled
.10 s intervals lose up to .000586 s precision. Offline reconstruction
reproduces the same core rejection. A private road-consumer copy that rounds
only IEEE-scale velocity residuals to zero yields duration 1.9591 s and a
successful solve with unchanged core/weights. The exact failing-cycle snapshot
was not recorded by the slower Main logger, so attribution to that cycle
remains an inference. The reproduction and **unapplied** review patch are in
`results/nmpc_parking/rear_alignment_audit_20261109T135947_530551Z/`.
Production use requires approval because Road integration is explicitly protected.

### Approved production roundoff correction (2026-11-10)

The subsequent task explicitly approved only this numerical-zero correction.
`reference_adapters.road_reference` now normalizes finite signed velocities with
`abs(v) <= 64 * math.ulp(1.0)` to exact `0.0`, before direction classification
and time integration. The fixed tolerance is **1.4210854715202004e-14 m/s**:
64 binary64 ULPs at a fixed 1 m/s scale cover the observed 2.9976e-15 m/s
residual (13.5 ULPs) with a small arithmetic margin. It is not a physical stop
threshold and does not scale with maximum trajectory speed. Values just above
the tolerance, +/-1e-6 m/s and +/-0.01 m/s retain their exact signed values.

The reviewed proposal copied the message at the NMPC Road consumer and scaled
its threshold by the maximum message speed. The production version instead
uses the existing Road conversion boundary and a fixed numerical scale. This
avoids message copies and ensures other readers of Road ReferenceTrajectory
use the same stop timing. The source message is immutable; native timestamps,
geometry, actor-origin coordinates and external goal metadata remain intact.
Only Road conversion changes. Parking conversion, rear-axle adaptation, common
model/solver/weights, road command adapter, gear supervisor, planning freshness
and traffic-signal code are unchanged.

Existing stop logic truncates the reachable prefix at a stop and holds it; no
fake positive speed is inserted into `ds/mean(abs(v))`. Both signs of residue
become zero before sign classification. Local signal/approach stops remain
`is_stop=true`, `is_final_goal=false`; a new moving GREEN message replaces the
cached stopped reference. Nonfinite velocities still fail closed.

Replaying the same recorded nearby snapshot on the original production code
reproduced duration 5,130,009,012,580.44 s, horizon dt error .0005859375 s and
INVALID_REFERENCE. With the production fix: duration 1.9591222567 s, maximum dt
error 5.27e-16 s, SUCCESS, constraint violation 2.84e-14. The precise original
failed-cycle snapshot was not captured; the nearby-record replay establishes
the failure mechanism, not the missing cycle's exact input.
Evidence: `results/nmpc_integration/20261110T134350_120032Z/replay_before.json`
and `replay_after.json`. All historical failures and the unapplied proposal
remain unchanged.

Twenty-one regression cases cover positive/negative residue, exact zero,
forward/reverse local stops, all-stop direction, real low speed, the exact
tolerance boundary independent of high snapshot speed, native timing,
nonfinite rejection, and actual Common Core RED hold/GREEN restart solves.
Full host suite: **537 passed**, same two global lint failures and one existing
copyright skip. All three changed Python files pass focused flake8/pep257 and
compilation; `project_support` builds successfully. The initial unsourced
pytest collection lacked ROS types; the sourced sandbox additionally failed
two ROS initialization tests, both covered successfully by the host suite.

### Integrated live results (2026-11-10)

Epic CARLA 0.9.16 / Town05: **Road NMPC + Parking NMPC SUCCESS / PARKED**.
New source identity:
`822dfd4cb64c1d155cb5b3e62efadfcf7af0c5fe45e5f522ac46609a43602b13`.

| Stage | New evidence under results/nmpc_parking | Solves | p95 ms |
| --- | --- | ---: | ---: |
| Shadow | shadow/20261110T140604_152331Z | 1208/1208 | 8.509 |
| A / F | active_segment0/20261110T140832_284141Z | 341/341 | 6.808 |
| B / F/R | active_segment01/20261110T140933_075507Z | 458/458 | 7.513 |
| C / F/R/F | active_segment012/20261110T141045_968233Z | 549/549 | 7.377 |
| D / F/R/F/R | active_full/20261110T141208_339893Z | 1157/1157 | 8.186 |

The following numbers are exclusively from the integrated run, not Stage D:

| Metric | Integrated result |
| --- | --- |
| Road solves / p95 / max | 548/548; 9.803 / 13.251 ms |
| Road CTE RMSE / max | .091288 / .230868 m |
| Road yaw RMSE / max | 1.48330 / 3.93263 degrees |
| Road velocity RMSE / max error | .305911 / 1.209633 m/s |
| Road maximum actual speed | 9.01719 m/s |
| 2413 stop detection / stable hold | .017913 m/s / 2.000 s |
| 2413 stop-line distance / minimum on RED | .926470 / .906190 m |
| 2413 GREEN restart latency / 2395 | 1.250 s / GREEN pass |
| RED crossings / violations | 0 / 0 |
| Parking solves / p95 / max | 1144/1144; 9.064 / 16.105 ms |
| Parking CTE RMSE / max | .086453 / .302454 m |
| Parking yaw RMSE / max | 2.29520 / 9.02633 degrees |
| Parking sequence / cusps / gear safety | F/R/F/R / 3 / PASS |
| Final position / yaw | .192294 m / .304169 degree |
| Final speed / hold | .000123570 m/s / 1.000 s |
| Minimum clearance / collision | .661068 m / 0 |
| Combined solves / failures | 1692/1692 / 0 |
| Combined mean / median / p95 / max | 6.71436 / 6.77180 / 9.21006 / 16.10488 ms |
| Solve >100 ms / infeasible / NaN / Inf | 0 / 0 / 0 / 0 |
| Road missed cycles / cycle overruns | 0 / 0 |
| Parking FOLLOW missed cycles (derived) | 0; maximum solve gap 104.380 ms |
| INVALID_REFERENCE / planning stale | 0 / 0 |
| Maximum reference receipt / header age | .285882 / 1.300000 s |
| Ownership conflicts / overlapping movement | 0 / 0 |

Parking missed cycles use monotonic solve gaps within the same FOLLOW segment:
>150 ms, floor(gap/.1)-1, excluding intentional holds/transitions. Total Parking
computation-cycle duration is not directly instrumented. Solver duration and
independent publication leases are recorded. Live rear offset was 1.388632045 m,
from unchanged measured Vehicle geometry (about 4.7 micrometers from historical
1.3886274 m). No tuning; physical body yaw, signed reverse and cusp horizons pass.

The passive observer recorded 1174 full-run samples: no Parking commands during
Road, no Road commands during Parking, no Stock forwarding during Road, and no
overlapping movement. The shared parking supervisor DDS endpoint exists while
waiting, but sends no Road-phase commands. Parking NMPC activates after
acquisition; Road publisher=0, parking publisher=1. ParkingFollower tracking
output is not an additional movement publisher; BRAKE/SHIFT remains authoritative.

Evidence:

- Road: `results/nmpc_active/FULL/20261110T141437_182278Z/validation.yaml`
- Main: `results/main_full_mission/mission_20261110T141445_614788Z/result.yaml`
- Parking: `results/main_full_mission/mission_20261110T141445_614788Z/parking/20261110T141454_530892Z/`
- Analysis: `results/nmpc_integration/20261110T134350_120032Z/analysis_20261110T141913_484121Z/acceptance.yaml`
- Counts: `results/nmpc_integration/20261110T134350_120032Z/ownership_observer.jsonl`

### Historical strict handoff caveat — 2026-11-10 (resolved above)

Official runner and numeric/parking acceptance pass. They do not establish
complete standstill before Road publisher release. The unchanged scenario's
`stopped_speed_mps=.15` allowed release at measured .069777 m/s. The independent
gate finished braking. Parking acquired at 1.22325e-6 m/s after 3.65 s stable
stop, with zero Road publishers and no conflicting commands.

One `NONSTATIONARY_SETUP_COMMAND` router guard appeared after Road release.
A final queued command arriving after disengagement fits the timestamps, but
the exact rejected payload was not captured. Protection braked; stopped Stock
restoration cleared the latch successfully. This is separate from solver failure,
collision and ownership conflict, and remains explicitly reported.

A two-line, unapplied proposal uses existing `goal_speed_tolerance_mps:=0.05`
only for NMPC Main runs. At that time explicit approval was roundoff-only; additional
scope approval and a new Full Mission were required. The plan stayed ACTIVE
until the 2026-11-11 acceptance recorded above. Details/proposal under the integration audit:
`handoff_guard_audit.yaml`, `strict_road_stop_PROPOSAL_NOT_APPLIED.patch`.

Startup initially omitted NMPC-ready mode. The existing recovery tool replaced
only the stopped control container, preserving ego 138, interface, gate, planner
and tick ownership; parameters matched prior snapshots. Correct fresh launch:
`bash scripts/run_full_mission_main.sh stack --controller-mode nmpc_active --rviz false`.
No Autoware source/install was modified. The existing stack and separately owned
recovery/converter processes remain alive with a stopped ego after validation.

## Performance

Per-run files include parking_control.csv, parking_predictions.jsonl,
nmpc_summary.yaml, source snapshots/hashes and existing path/reference/telemetry/
collision/scene evidence. Active runs add parking_publications.csv.
The analyzer records segment tracking, solver timing, acceleration/jerk/steering
metrics, reverse yaw-sign agreement, cusp terminal speeds and physical final
metrics. Live acceptance requires 100% solves, p95<50 ms, no >100 ms solve,
zero collision/ownership errors, clearance>.50 m, final <=.25 m/1 degree,
|v|<=.05 m/s and >=1 s hold. Current-source Shadow/A/B/C/D and Full Mission
numeric/parking acceptance passed; strict Road release ordering is now completed above.
Failed and superseded runs remain separate.

## Known limitations

- Previous 2026-11-10 regression: 537 passed, two existing global flake8/pep257 failures,
  one existing copyright skip. Pure reference/core/parking focused suite:
  188 passed; Road ROS regressions also pass in the host full suite. Changed-file lint,
  compilation, shell syntax and project_support build passed.
  Global lint scans results snapshots too; newly preserved snapshots add older
  formatting findings. Historical evidence has not been rewritten to remove them.
- Low-quality CARLA startup attempts crashed/OOM; use the protected Epic setup.
- Historical commanded steering and a single inner wheel angle are unsuitable
  bicycle-input proxies in tight turns. The failed evidence remains preserved.
- Earlier actor-origin tracking failed the unchanged corridor guard. The approved
  rear-axle boundary correction passed all parking stages and final alignment.
- Road roundoff and strict complete-stop-before-Road-release are both validated;
  the latest full mission is SUCCESS/PARKED as documented above.
- Installed interface overspeed braking against the protected higher reference
  speeds produces substantial measured acceleration/jerk; it remains unchanged.
- No new HUD display is included; it is optional and control-independent.
- Existing global flake8/pep257 failures and copyright skip remain visible.

Historical consolidated evidence and metrics:
`results/nmpc_parking/report_20261109T150159_830637Z/report.yaml`.
The final test command explicitly selects `tests` and
`ros2_ws/src/project_support/test`; running unscoped pytest additionally collected
preserved historical test copies and failed with ImportPathMismatch. No actual
test was removed or newly skipped. New files pass targeted flake8/pep257;
Python compilation, shell syntax and the project_support build pass.

## Next step

Common NMPC Road + Parking integration and strict handoff are complete. Only a later
separately requested task may implement alpha/beta
Context-Adaptive weight scheduling. No scheduling is implemented here.
