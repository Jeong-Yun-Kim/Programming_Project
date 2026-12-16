# Context-Adaptive Common Kinematic NMPC

> 11월 중간발표 시점의 상태와 승인 기록이다. 12월의 [통합 비교](adaptive_safety_recovery.md)와 [α·β 분리 실험](studies/nmpc_ablation/README.md)은 이후 진행했다.

Status: **accepted live SUCCESS / PARKED, 2026-11-11 KST**.
Road and Parking both use Context-Adaptive NMPC. The execution plan is
[COMPLETED](exec-plans/completed/context_adaptive_nmpc.md). Development is frozen for
midterm preparation; no comparison experiments or weight optimization were started.

## Architecture and protected behavior

`ReferenceTrajectory + Projection + exact 21-node horizon → ContextFeatures → ContextScheduler → AdaptiveWeightProvider → KinematicNMPC.solve(weights=..., goal_precision=...)`.

Road and Parking reuse the same existing CasADi/IPOPT implementation, state
`[X,Y,psi,v]`, controls `[a,delta]`, dt=.10 s and N=20. Dynamics, constraints,
reference adapters, Hybrid A*, geometry, speed profile, stop/gear supervisor,
strict handoff, actuator maps, publisher leases and CARLA ownership remain intact.
The scheduler does not see signal IDs/colors, route percentage, coordinates as
scenario triggers, scenario labels or perception. Its public context uses actor
origin. Parking's existing private rear-axle model view is retained.

`fixed` remains the rollback default of the existing runners. The new context
runner explicitly selects adaptive mode. Fixed actual + adaptive shadow runs two
instances of **the same core implementation**; only the actual result can reach
the existing command path. Shadow failures stop validation and are recorded.

Shadow solves and context file serialization run in a bounded asynchronous worker,
reusing the existing parking evidence writer. The worker receives immutable input
snapshots and has no control publisher. Queue overflow, storage error or a failed
shadow solve fails validation; evidence is drained on shutdown. Existing command
lease/freshness limits are unchanged. A forced worker-delay test verifies that
recording does not block the actual control path.

## Independent alpha and beta

Alpha is maneuver demand, beta is actual final parking goal precision demand.
Neither is derived from the other. **Low speed alone does not increase alpha.**
Constant zero, .5, 2 and 8 m/s straight references all have zero raw alpha.

| Component | Statistic / normalization |
| --- | --- |
| Curvature | 85th percentile of 21 preview absolute curvatures; smoothstep from .005 to .065 /m |
| Speed change | 85th percentile of 20 absolute `(v[i+1]-v[i])/.1`; smoothstep from .15 to 1.05 m/s² |
| Reverse | Configured .35 for a negative current segment direction; zero forward |
| Cusp | Current segment's existing projection remaining distance, only if endpoint is a cusp; smoothstep from 1.875 m to .30 m |
| Clearance | `unavailable`; no stable live/preview clearance input. Existing swept-path/drive clearance remains an independent safety audit |

The max of these bounded components is alpha_raw: an independently demanding
maneuver cannot be diluted by calm components. Alpha follows an exponential
filter with rise tau=.20 s / fall tau=.80 s and rise/fall slew limits 3.0/1.5 per
second. Actual simulation elapsed time (capped at .10 s per solve) advances the
filter; same-time wall refresh does not materially advance it. Clock discontinuity
starts a new filter epoch. Ordinary Road snapshot replacement does not reset it.

Threshold evidence: protected Main run
`results/main_full_mission/mission_20261110T154642_987950Z` has Road absolute
curvature p50=.001295, p95=.041861, Parking p50=.064559 and p90=.205441 /m.
The .005 deadband exceeds the straight Road floor; .065 corresponds to the
Parking median and places ordinary .04/m road curves inside the ramp. The 85th
percentile rejects one noisy horizon sample while seeing sustained upcoming curves.
Road reference acceleration p90=1.049914 m/s² supports the 1.05 upper threshold;
parking acceleration is bounded at .60 m/s². Spatial stop-tail outliers in the
archived raw road snapshots are **not** used as thresholds; runtime uses the
accepted time-sampled horizon. The .15 deadband separates constant-speed roundoff
from actual acceleration. Reverse .35 is a conservative engineering prior: the
successful path includes a long low-curvature final reverse and two high-curvature
maneuver segments, so reverse alone must not saturate alpha. Cusp 1.875 m is the
existing 1.5²/(2*.6) forward braking distance, including the 1.50 m slowdown zone.
No weight optimization or scenario-specific calibration was performed.

Beta hard gate requires a valid explicitly bound FinalGoal, matching trajectory /
projection / horizon, the semantic actual final segment and `goal_in_horizon()`.
Any broken gate returns beta=0 immediately. Road stops, RED, Parking Approach and
all intermediate cusp stops are never final goals.

Distance ramp: smoothstep((1.50 - remaining_to_goal)/(1.50 - .50)). It uses planned
path distance, not Euclidean shortcut distance. Because the verified final speed
profile first places the goal inside the 2 s horizon at about .553 m remaining,
a distance ramp alone would jump close to 1 at that boundary. Multiply it by
smoothstep((horizon_end_time - actual_goal_time)/.50 s), clipped to [0,1]. This
makes horizon entry continuous without retaining stale beta. It is a geometric
horizon-entry ramp, not an additional time filter. In the protected-input replay,
first beta=.188 at .553 m, and maximum beta=1.

## Weights and actual FinalGoal cost

All values are in `configs/context_adaptive_nmpc.yaml`.
**Initial engineering precision weights; not yet optimized.**

| Weight | alpha=0 | alpha=1 |
| --- | ---: | ---: |
| q_y | 3.2 | 4.8 |
| q_psi | 2.4 | 3.6 |
| q_v | 1.8 | 2.2 |
| q_a | .12 | .08 |
| r_delta | .24 | .16 |
| q_jerk | .07 | .03 |
| q_steer_rate | .28 | .12 |

Linear interpolation recovers the fixed weights at alpha=.5. Reference-terminal
weights stay 8/6/4, lateral-acceleration weight stays 0. Bounds are the configured
endpoint extrema, validated finite/positive at load and checked on every update.

The only core objective extension is:

`beta * [16*((X[k]-X_goal)^2+(Y[k]-Y_goal)^2) + 12*wrap(psi[k]-psi_goal)^2 + 8*(v[k]-v_goal)^2]`.

Goal position and physical body yaw are the actual explicit FinalGoal. For Parking,
the same `HybridAStar.axle` conversion used for states/references converts this
actual goal into the model frame. This is a two-coordinate actual-position cost,
not lateral reference error. Final acceptance still uses the actual actor-origin
position/yaw/speed and independent clearance/collision evidence.

Choose the first node at the stopped final goal, which can be inside the horizon;
all later reference nodes are verified to hold the identical goal. When the
current measured node is already clamped, use node 1 (the first controllable hold
node), since node 0 is constrained to the measurement. Stale identity, wrong node,
non-clamped tail or goal mismatch is rejected. No cusp can become a goal term.
Beta=0 gives the exact old cost at the **same injected weights**. Six pre-edit cold
solver cases are saved in `tests/fixtures/nmpc_fixed_golden.json`; objective,
predicted states and all controls are checked within numerical tolerances.

## Evidence and diagnostics

Each consumer records `context.csv` and full `context_horizons.jsonl`. Fields include
features, alpha_raw/alpha/beta, hard gates, goal node and horizon margin, all weights,
actual weights/beta, solver results and model predictions. Shadow context weights
are explicitly identified as evaluated adaptive weights; actual weights remain fixed.
`/project/nmpc/context` provides live diagnostics to the read-only Demo HUD.
HUD adds controller name, alpha/beta, solver ms and segment, reusing speed/target,
CTE and gear displays; no control publisher, tick or world-setting change.

Combined evidence aligns ROS GameTime with CARLA elapsed time using Main telemetry,
then exports `context.csv`, `solver.csv`, `summary.yaml`, alpha/beta/speed and weight
timelines (PNG and SVG). Original clock domains and the measured offset are recorded.
The runner uses `scripts/observe_nmpc_handoff.py` and `scripts/nmpc_mission_audit.py`
from the checkout. The same audit reads explicit input directories during replay.

### 보존한 실험의 재분석

ROS 및 프로젝트 Python 환경을 준비한 뒤 다음과 같이 실행한다. 입력 세 디렉터리의
상위 경로는 바꿀 수 있다. 마지막 디렉터리명은 당시 observer, Road, Main 기록을
서로 연결하는 실행 ID이므로 보존한다. `--output`은 아직 존재하지 않는 별도 경로다.

```bash
.venv/nmpc/bin/python scripts/analyze_context_adaptive_nmpc.py \
  --context-run "$ARCHIVE/context_adaptive_nmpc/full_mission/20261110T185638_417295Z" \
  --road-run "$ARCHIVE/nmpc_active/FULL/20261110T185640_226885Z" \
  --main-run "$ARCHIVE/main_full_mission/mission_20261110T185648_781489Z" \
  --output "$REVIEW_ROOT/adaptive-20261110"
```

여기서 `ARCHIVE`는 원본 `results`에 해당하는 데이터 루트, `REVIEW_ROOT`는 검토자의 출력 루트다.
세 입력에는 CSV, JSONL, YAML, 설정 스냅샷, 소스 해시 기록을 포함한다. 분석 결과의
`evidence_kind: historical_replay`는 당시 기록에 대한 판정이다. 원래 실패 기록은
`FAILED`, 최상위 판정이 없는 중단 기록은 `INCOMPLETE`이고 둘 다 종료 코드는 2다.
관측되지 않은 cusp의 β 최댓값은 `null`, 실제 0을 관측한 경우는 `0.0`이다.
데이터 전용 사본에서는 Road와 Parking 각각의 보존된 설정·보정 파일을 당시 해시와
대조한다. Python 파일을 생략한 수는 `summary.yaml`의 `source_verification`에
기록한다. 제공된 Python 파일도 해시만 읽는다.

현재 실험에서 주차 단계의 승인서는 각 solve의 시각·세그먼트·phase를
`context.csv`와 대조하고 실측 가중치 모드와 shadow 여부를 기록한다.
단독 주차 단계의 실제 제어 모드는 `fixed`다. 실제 adaptive 주행은 현재 Full
identity의 fixed actual + adaptive shadow 통합 승인 후에 시작한다.

주차 단계만 보존된 경우에는 `validation.yaml`을 포함한 단계 디렉터리를 지정한다.
출력에서 `original_status`는 당시 승인, `recomputed_status`는 원시 주행 자료의
현재 계산, `status`는 두 근거를 합친 역사적 판정이다.
별도의 상세 지표만 계산하는 기존 주차 CLI는 `--stage` 없이 사용한다. 이 모드의
기본 출력은 `results/nmpc_parking/analysis/<UTC>`이며 `--output`으로 바꿀 수 있다.

```bash
.venv/nmpc/bin/python scripts/analyze_nmpc_parking.py \
  "$ARCHIVE/nmpc_parking/shadow/20261109T131237_616487Z" --stage shadow \
  --output "$REVIEW_ROOT/shadow-20261109"
```

## Execution

Start the existing Epic CARLA server and exactly one Main stack:

```bash
bash scripts/run_full_mission_main.sh stack --controller-mode nmpc_active --rviz false
```

Main uses the checkout's verified signal OSM and the installed Town05 point cloud.
Set `TOWN05_POINTCLOUD_MAP` if the PCD lives outside `~/autoware_data/maps/Town05/`.
Build the project package and the verified Main planner overlay in a fresh checkout.
The Road runner requires current A–E approvals before FULL. Run each stage under
its documented stopped-ego preconditions and continue only after PASS.

With the stopped existing ego, refresh current-source parking admission stages,
run fixed actual + adaptive shadow, then the adaptive mission:

```bash
bash scripts/run_context_adaptive_nmpc.sh prepare
bash scripts/run_context_adaptive_nmpc.sh shadow
bash scripts/run_context_adaptive_nmpc.sh mission --weight-mode adaptive
```

Prepare reuses current-source PASS stages only. It runs the established follower
shadow → fixed segment 0 → fixed F/R → fixed F/R/F → fixed F/R/F/R prerequisites,
with adaptive shadow also evaluated. The adaptive mission is rejected unless a
current-source adaptive shadow Full Mission has passed. These are implementation
validation and regression checks, not Fixed-vs-Adaptive comparison experiments.

## Final verification

- Pre-edit focused baseline: 188 passed. Pure scheduler/core suite: 39 passed,
  including six saved pre-edit solver cases. Evidence corruption tests: 9 passed.
- Complete final regression: **628 passed, 2 existing global lint failures, 1
  copyright skip** (107.18 s). ROS_DOMAIN_ID=83 isolates tests from the live stack.
  The failures are `test_flake8` and `test_pep257`, which scan legacy/generated/
  historical source. Added/modified line lint errors: **0**. New-file ament docstring
  checks pass. Earlier failed checks and unsourced/sandbox attempts are retained.
- Python compilation: 22 changed Python files PASS. Shell syntax PASS.
  `colcon build --packages-select project_support --symlink-install` PASS.
- Accepted control source/config snapshot: **29/29** match the current files.
  The protected reference/model/safety/geometry audit has 18/18 unchanged files.
- Protected parking input replay: 1144/1144 adaptive solves, p95 7.263 ms,
  max 15.163 ms, false beta=0, beta max=1. This is offline evidence.
- Test/build/source evidence: `results/context_adaptive_nmpc/offline/20261110T181503Z`.
  Replay: `results/context_adaptive_nmpc/offline/20261110T183158_967772Z`.

## Accepted shadow and adaptive Full Mission

Current-source parking admission (shadow, F, F/R, F/R/F, F/R/F/R) passed before Main.
Fixed actual + adaptive shadow Main passed SUCCESS/PARKED, strict handoff and all
context/safety checks. Adaptive shadow: **1686/1686**, mean 6.662 ms, median 6.743 ms,
p95 9.251 ms, max 16.864 ms, failures/overruns/false beta 0. Evidence:
`results/context_adaptive_nmpc/shadow/20261110T185129_942594Z`.

The subsequent adaptive actual Main passed in one uninterrupted Road + Parking run:

| Acceptance | Accepted adaptive actual value |
| --- | --- |
| Main / parking | SUCCESS / PARKED |
| Road / Parking controller | Context-Adaptive NMPC / Context-Adaptive NMPC |
| Sequence | Road, 2413 RED/GREEN, 2395 GREEN, strict handoff, F/R/F/R, final beta |
| Road CTE RMSE / max | .086178 / .251407 m |
| Road yaw / velocity RMSE | .025038 rad (1.435 deg) / .296548 m/s |
| Parking CTE RMSE / max | .069907 / .262681 m |
| Parking yaw / velocity RMSE | .033990 rad (1.948 deg) / .625863 m/s |
| Final position / yaw | .191834 m / .018158 deg |
| Final speed / stable hold | .000037109 m/s / 1.000 s |
| Minimum swept-drive clearance | .694551 m |
| 2413 stop hold / restart latency | 2.000 / .450 s |
| Minimum RED stop-line distance | .426923 m |
| 2395 | GREEN pass |
| Road release speed / continuous strict stop | -.000111941 m/s / 1.10 s |
| Parking acquisition speed / command overlap | -2.97e-9 m/s / 0 |
| Cusps / stop-before-shift / measured gear confirmation | 3 / PASS / PASS |
| Road / Parking successful solves | 588/588 / 1146/1146 |
| Combined successful solves | 1734/1734 |
| Mean / median / p95 / max solve time | 7.222 / 7.076 / 10.726 / 17.202 ms |
| Road / Parking p95 | 9.536 / 11.010 ms |
| Solver failure / 100 ms overrun / infeasible / NaN / Inf | 0 / 0 / 0 / 0 / 0 |
| Collision / RED violation / ownership conflict | 0 / 0 / 0 |
| INVALID_REFERENCE / planning stale | 0 / 0 |
| Weight bound / alpha slew / beta ramp / actual injection violation | 0 / 0 / 0 / 0 |

The unchanged gear supervisor measured .000441/.000294/.000425 m/s at the three
confirmed gear changes and held each actual gear confirmation for .20 s. No
next-direction tracking occurred before confirmation. Strict passive observations
verify publisher release → acquisition → movement, with no overlap or rejection.

Protected-baseline CTE/yaw/velocity RMSE was checked only as a regression guard;
none deteriorated materially. Road max CTE increased while remaining below .35 m.
This is not a repeated or controlled Fixed-vs-Adaptive research comparison and does
not establish performance superiority.

## Observed context

| Context (analysis grouping only) | Alpha mean | Alpha range |
| --- | ---: | --- |
| Calm straight | .1373 | .00010–.7995 |
| Curve | .6739 | .3825–.9967 |
| Curve approach | .9892 | .9826–.9920 |
| Signal deceleration | .9412 | .5721–.9999 |
| RED stop | .1676 | .00050–.9571 |
| GREEN restart | .5040 | .00010–.9941 |
| Parking Approach | .5831 | .1633–.9973 |
| Parking forward | .7416 | .00028–1.0000 |
| Parking reverse | .8396 | .3500–1.0000 |

All three cusp peaks are 1.0. Calm-straight grouping includes the slower filter
fall after a maneuver, explaining its transient maximum. Scenario/signal labels
are used for post-run reporting only; they are never scheduler inputs.

Beta maximum is **exactly 0** for Road, signal, Parking Approach and intermediate
cusps; false activations **0**. The first activation was during FOLLOW on the
semantic final segment at CARLA elapsed **1785.953374 s**, mission time
**192.400003 s**, actor-origin pose **(-87.328873, 58.950111)**, planned remaining
distance **.600019 m**, prediction node **20**, beta **.011543**. Maximum beta=1.
The largest sampled beta increment was .511626. The slow reference profile's
projected time advances faster than vehicle time near the goal, so the configured
continuous horizon-margin ramp completes over a short physical interval. Analytical
ramp violations are zero; do not claim an extra beta slew limit. Alpha slew violations
and clock/filter resets are both zero.

## Comfort and remaining limitations

Uniform Road+Parking **NMPC output-command** metrics (same-stamp last output retained,
finite differences only within each stream for 0<dt<=.5 s, moving requires both
adjacent |v|>.1 m/s): acceleration RMS **.791550 m/s²**, jerk RMS **1.373891 m/s³**,
moving max jerk **4.850050 m/s³**, steering RMS **.274580 rad**, steering-rate RMS
**.126400 rad/s**. These describe commands, not measured body comfort.

The existing raw parking motion audit is also retained: acceleration RMS
**4.058520 m/s²**, jerk RMS **59.939222 m/s³**, moving max jerk **261.665280 m/s³**,
steering RMS **.331631 rad**, steering-rate RMS **.134354 rad/s**. Existing parking
actuation/speed oscillation remains. No actuator/speed-profile change or comfort
improvement claim is part of this task.

Clearance is unavailable to the scheduler; swept-drive clearance remains a separate
safety measurement. Weights are initial engineering values, not optimized. There
is one accepted adaptive end-to-end run. The HUD additions passed offline rendering,
freshness and completed-controller identity tests; final video polish and recording
are separate work. Expired live alpha/beta numbers are not presented as fresh data.

## Preserved failed attempts

1. First parking fixed actual segment 0: command lease age .1648 s exceeded the
   unchanged .150 s guard, with 68 successful solves and collision 0. Shadow work
   and context serialization were moved to the existing bounded asynchronous worker;
   forced-worker-delay/nonblocking and failure-propagation tests pass. All subsequent
   current-source admission stages passed. I/O is not asserted to be the sole cause.
   `results/nmpc_parking/active_segment0/20261110T183638_542807Z`.
2. First Main shadow: 194 ms callback gap coincided with about .22 s delayed/burst
   DDS receipts in an independent observer. A .200 s-old command was rejected by
   the unchanged .150 s Road guard. 387/387 actual and shadow solves succeeded,
   collision 0; the exact host/DDS cause is unconfirmed. The next identical-source
   shadow and subsequent adaptive actual runs passed with no rejection. No guard
   was relaxed and no rejected run is counted as a success.
   `results/context_adaptive_nmpc/shadow/20261110T184902_711180Z/delay_diagnosis.json`.

## Final evidence and freeze

- Adaptive acceptance root: `results/context_adaptive_nmpc/full_mission/20261110T185638_417295Z`.
- [Alpha/beta/speed timeline](https://github.com/Jeong-Yun-Kim/Programming_Project_Results/blob/02780b0be41c76a66ccce79612996b9118a84b9a/context_adaptive_nmpc/full_mission/20261110T185638_417295Z/alpha_beta_timeline.png).
- [Weight timeline](https://github.com/Jeong-Yun-Kim/Programming_Project_Results/blob/02780b0be41c76a66ccce79612996b9118a84b9a/context_adaptive_nmpc/full_mission/20261110T185638_417295Z/weights_timeline.png). SVG exports accompany both PNGs.
- [Context CSV](https://github.com/Jeong-Yun-Kim/Programming_Project_Results/blob/02780b0be41c76a66ccce79612996b9118a84b9a/context_adaptive_nmpc/full_mission/20261110T185638_417295Z/context.csv), [solver CSV](https://github.com/Jeong-Yun-Kim/Programming_Project_Results/blob/02780b0be41c76a66ccce79612996b9118a84b9a/context_adaptive_nmpc/full_mission/20261110T185638_417295Z/solver.csv),
  [summary](https://github.com/Jeong-Yun-Kim/Programming_Project_Results/blob/02780b0be41c76a66ccce79612996b9118a84b9a/context_adaptive_nmpc/full_mission/20261110T185638_417295Z/summary.yaml).
- [Strict safety acceptance](https://github.com/Jeong-Yun-Kim/Programming_Project_Results/blob/02780b0be41c76a66ccce79612996b9118a84b9a/context_adaptive_nmpc/full_mission/20261110T185638_417295Z/analysis_20261110T190038_296423Z/acceptance.yaml).
- Main: `results/main_full_mission/mission_20261110T185648_781489Z`.
- Parking: `results/main_full_mission/mission_20261110T185648_781489Z/parking/20261110T185657_906964Z`.
- Existing Notion project home, design, development record, problems and evaluation
  pages updated in place; no duplicate pages created.

**STOP DEVELOPMENT FOR MIDTERM.** Do not start Fixed/Stock comparison, optimization
or NPC experiments. Next: demo preparation → Adaptive video → Stock video → photos → PPT.
