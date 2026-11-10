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


Notion: updated existing project/development/problems/evaluation pages directly; receipts in notion_update_receipts.json.
Evidence preservation: 3286 prior files checked, none missing. Existing live runtime logs appended naturally and mission.lock changed owner; historical metric/result/analysis files were not rewritten.
