# Main Full Mission: active trajectory freshness diagnosis

## Status and scope

The startup route/trajectory fix is preserved. The second failure is an actual
planning-age violation, independently observed on the wire; it is not a CARLA/ROS
clock subtraction error. No freshness, speed, signal or collision threshold has
been increased. No NPC, parking, reference or Autoware source/installation changed.
The combined [completed plan](exec-plans/completed/main_full_mission_startup_race.md)
is accepted after two complete live missions passed on the same existing Epic
CARLA stack, including cached-message startup on the repeat run.

Evidence: `results/trajectory_stale/20261025T065414_816715Z/`. This includes initial
worktree hashes/diff, historical logs, actual graph, independent stage receipts,
snapshots, processing profiles, and the unchanged-policy diagnostic mission.

## Historical failures

Both `mission_20261025T064717_691073Z` and
`mission_20261025T064830_367235Z` accepted a new route/trajectory, engaged and
accelerated before MainTelemetry stopped them. Results, coordinator/road/signal
logs, signal YAML/CSV, smoother snapshots/readback/remaps and actor inventory
were read. Inventory was ego-only (21/17 samples), max_vel readback was 11.11,
and cleanup/signal restoration succeeded. Signal processes were interrupted by
cleanup after the MainTelemetry failure.

The complete available final 10-second tables, including every requested speed
and stage maximum column, are in
`historical_telemetry_tables.md`[^local-1].
The first run recorded only 1.8 seconds of trajectory telemetry; a 5–10 second
history cannot be reconstructed for that run. The second has the full window.
Neither historical CSV recorded receipt age or the failing sample itself.

Representative repeat samples (all engaged):

| ROS time | Ego m/s | Header age s | Nearest target m/s | Trajectory max m/s | Optimizer max | Motion max | Smoother input max | Smoother output max |
| --- | ---: | ---: | ---: | ---: | ---: | --- | ---: | ---: |
| 120.650001797 | .208525 | 1.100000016 | .250082 | 7.225465 | 13.888889 | absent | 13.888889 | 7.225465 |
| 120.850001800 | .635028 | 1.300000019 | .403164 | 7.225465 | 13.888889 | absent | 13.888889 | 7.225465 |
| 121.050001803 | .702052 | 1.500000022 | .560284 | 7.225465 | 13.888889 | absent | 13.888889 | 7.225465 |
| 121.250001806 | .847029 | 1.700000025 | .835369 | 7.225465 | 13.888889 | absent | 13.888889 | 7.225465 |
| 121.450001809 | 1.025692 | 1.900000028 | 1.048024 | 7.225465 | 13.888889 | absent | 13.888889 | 7.225465 |

The old `motion_velocity_max_mps` column was absent because its subscription used
`.../motion_planning/motion_velocity_planner/trajectory`, which has no publisher.
The actual remapped output is `.../lane_driving/trajectory`. This observability bug
does not cause the final trajectory to stop; the diagnostic topic is now corrected.

## Actual pipeline

Confirmed with `get_*_names_and_types_by_node`, live endpoints and installed launch
remaps, not inferred from node names. `graph_initial.json` and probe
`graph_events.jsonl` preserve the full publisher/subscriber lists.

| Publisher node | Output topic |
| --- | --- |
| behavior_path_planner | `/planning/scenario_planning/lane_driving/behavior_planning/path_with_lane_id` |
| behavior_velocity_planner | `/planning/scenario_planning/lane_driving/behavior_planning/path` |
| elastic_band_smoother | `/planning/scenario_planning/lane_driving/motion_planning/path_smoother/path` |
| path_optimizer | `/planning/scenario_planning/lane_driving/motion_planning/path_optimizer/trajectory` |
| motion_velocity_planner | `/planning/scenario_planning/lane_driving/trajectory` |
| scenario_selector | `/planning/scenario_planning/scenario_selector/trajectory` |
| velocity_smoother | `/planning/scenario_planning/velocity_smoother/trajectory` |
| planning_validator | `/planning/trajectory` |

The chain preserves the planning-cycle stamp from behavior_path_planner. The
header is not a new transport timestamp on each publish. Brief same-stamp delivery
is possible, but continuous receipt alone does not prove a current planning
solution. Older-than-2-second solutions remain invalid while driving.

## Independent live reproduction and first delayed stage

The existing single server/interface/stack was reused. The probe has subscriptions
and read-only graph/parameter/component queries only: no route/engage/control,
CARLA client, tick, sensors or actor mutation. A first probe aborted before
subscription initialization due to a Python ROS reserved property name; it is
preserved separately and was not counted as a measurement.

The measured idle probe (`probe_20261025T065610_750955Z`) already showed delayed
planning with the original smoother at 4.17 m/s, component ID 5. This rules out
the 11.11 override as a necessary cause.

Unmodified-policy diagnostic mission: `mission_20261025T065717_476098Z`, observed
by `probe_20261025T065706_056849Z`. At ROS **648.050009656**, engaged and odometry
speed **.858568490 m/s**, independent samples show:

| Stage | Publisher count | Receipt age (monotonic s) | Header age (ROS s) |
| --- | ---: | ---: | ---: |
| behavior_path_planner | 1 | .024 | .25 |
| behavior_velocity_planner | 1 | .158 | .50 |
| elastic_band_smoother path | 1 | .126 | .50 |
| path_optimizer | 1 | .001 | .50 |
| motion_velocity_planner | 1 | .211 | 1.30 |
| scenario_selector | 1 | 1.111 | 2.05 |
| velocity_smoother | 1 | 1.054 | 2.05 |
| planning_validator / final | 1 | .995 | 2.05 |

Thus final transport receipt is still within 2 s, while semantic planning age is
actually stale. The first output exceeding the selector's existing **1 s** gate
is motion_velocity_planner; the first sustained downstream publication gaps
appear at scenario_selector. Its source `publishTrajectory()` drops inputs above
`th_max_message_delay_sec`, and the stack logs these drops. Smoother and final
validator follow the resulting input gaps rather than independently ceasing work.

## Processing cost and smoother audit

Existing debug instrumentation (milliseconds, approximate medians while stopped):

| Stage/module | Processing ms |
| --- | ---: |
| behavior_path_planner total | 239.57 |
| behavior_velocity_planner | 126.15 |
| path_optimizer | 122.97 |
| motion_velocity_planner total | 296.00 |
| — out_of_lane | 171.83 |
| — road_user_stop | 69.41 |
| velocity_smoother | 70.23 |
| planning_validator | 70.05 |

Within out_of_lane, lanelet calculation is 104.642 ms and out-of-lane area
calculation 61.552 ms; marker generation is only .981 ms. Therefore removing debug
subscribers/visualization does not address this measured geometric-processing cost.
The installed CMake caches have empty build type; generated flags for path
optimizer, planning validator and motion planner contain no optimization flag.
An isolated optimized build of identical sources is the measured performance
remedy described below. The approved build writes only under this
project. Both plugins built with `-O2`, without `-DNDEBUG` or fast-math; all 45
input source files have identical before/after hashes. Original C++ tests report
10 tests, zero errors/failures/skips (colcon's combined CTest/gtest count).
The first build's C++ test link failed because this host exports mismatched
GoogleTest headers through `/opt/ros/humble/include`. A project-local deferred
CMake include puts ament's matching `gtest_vendor` headers first; the original
tests, installed headers and Autoware files remain unchanged. Both attempts are
preserved in `optimization_build*.log`.
CPU affinity permits all 16 logical CPUs and measured frequency is about 4.46 GHz;
no CPU/system setting was changed.

Smoother component list during diagnostic mission: **5 → 6 → 7**, exactly one
`/planning/scenario_planning/velocity_smoother` before/after/restore. Parameters
read back as **4.17 → 11.11 → 4.17**, `use_sim_time=True`. Graph endpoints remain
the same; input is selector output, output is the named smoother trajectory.
All six original remaps are preserved, including acceleration, operation mode,
external velocity limit and current limit. It continues producing output whenever
accepted input arrives. These measurements do not support a reload/remap failure.

## MainTelemetry changes

Previous guard: engaged, CARLA speed >.3 m/s, and either ROS header age >2 s or
monotonic receipt age >2 s. The clocks were correctly separated. However, the
failing sample was raised before being stored; upstream receipt/header times and
component status were missing. Simulation-time CSV throttling also bypassed the
wall receipt watchdog if `/clock` stopped.

The guard retains the same two limits and exception. The added snapshot is saved
before raising, and attached to result.yaml as `trajectory_stale_diagnostics`:
ROS/wall time, exact receipt/header ages/stamp/point count/max velocity/endpoints
and publisher counts for every trajectory stage, ego speed, engagement, route UUID,
CARLA signal states, parking phase, and smoother IDs/lifecycle/live graph.
Receipt and upstream header ages are also added to road_telemetry.csv. The wall
watchdog runs independently of the ROS-time CSV cadence, preserving actual stream
loss detection during clock pause. No old message is restamped or excused.

The four cases remain explicit: both fresh passes; both stale fails; fresh receipt
with stale header fails as old planning; stale receipt with fresh header fails as
lost transport. Startup remains the signal controller's existing guarded arming
sequence. A route reset cannot obtain a new trajectory merely by receiving an old
message again. Existing signal startup tests remain in the regression suite.

Focused diagnostics/main/startup/signal tests initially passed **91** tests;
the full repository suite then passed **303**, including NPC, parking/reverse,
ReferenceTrajectory and HUD. A sandbox-only attempt had four HUD DDS/log access
failures; the host rerun passed all tests. Two existing dependency warnings remain.
An intermediate hot-reload prototype passed 103 focused tests, but failed its
stopped live trial and was removed. The final startup-only implementation passes
**98 focused tests**. Final repository regression: **310 passed**, zero skips,
two existing dependency warnings. Python compilation, whitespace check and the
required `project_support` colcon build also passed.

The new snapshot path was exercised in `mission_20261025T071343_670370Z`:
at ROS 1633.150024335, final receipt age .872862 s, header age 2.000000029 s,
ego speed .918059 m/s and only `header_age_s` violated the unchanged limit.
Motion output and selector had just recovered (header .950000014 s), while the
smoother/final output still held the previous plan. This illustrates why one
failure snapshot alone cannot locate the first delayed stage: the independent
history and selector drop logs above establish it. The run failed safely,
recorded no collisions, and restored smoother ID 8 to original-parameter ID 9
with no cleanup errors. No full mission SUCCESS is claimed for this run.

## Performance fix and measured comparison

Keep both original algorithms, all nine enabled motion modules, all parameters,
remaps, assertions and thresholds. Build only `out_of_lane` and `road_user_stop`
with `-O2` in project-owned storage. `build_main_planner_overlay.py` runs their
original C++ tests and records source/library hashes before selecting an artifact.
The Main `stack` entry passes an explicit overlay path to the existing signal
launch. Its opt-in environment action runs after shell ROS setup, so underlay
setup cannot accidentally take precedence again. Default signal/NPC/Stock launch
behavior is unchanged. No active component is reloaded by this fix.

After sourcing the normal ROS/Autoware/project setup, prepare the artifact with:

```bash
python3 scripts/build_main_planner_overlay.py
bash scripts/run_full_mission_main.sh stack --rviz false
```

Only start a stack when no existing ego/interface is present, as enforced by the
existing entry point. `build/main_planner_overlay/current` selects an immutable
tested artifact; modified original source or modified library hashes fail closed.
The normal mission command remains unchanged. Building can take several minutes;
do it while stopped, before collecting timing measurements or driving.

Stopped same-stack comparison, with identical parameters and graph:

| Measurement | Original | Identical source `-O2` |
| --- | ---: | ---: |
| Motion velocity total median ms | 299.403 | 71.237 |
| out_of_lane median ms | 172.687 | 3.553 |
| road_user_stop median ms | 69.555 | 11.987 |
| Final receipt median s | .212 | .127 |
| Final header age median s | 1.30 | .85 |
| Final header age max s | 1.95 | 1.60 |

Raw probes: `probe_20261025T072916_152953Z` (original) and
`probe_20261025T073038_888015Z` (optimized). Aggregation excludes the first four
seconds of subscriber discovery; `ab_processing_comparison.json` preserves all
stage timing/processing summaries. This establishes a substantial compute-cost
reduction without changing safety semantics; the two live acceptances below also
verify sustained road behavior.

### Rejected live reload and recovery

The first stopped A/B attempt tried unloading only motion_velocity_planner from
its shared container. The installed container exited with SIGSEGV (-11) during
unload, before any optimized component was loaded. This was caused by the attempted
lifecycle operation, not by the original trajectory stale failure. It is preserved
in `overlay_trial_20261025T072441_805600Z` and the stack log. The prototype and its
tests were archived as `abandoned_hot_reload_*`; no hot-reload API remains in the
production planner helper.

Recovery restarted only the confirmed-exited three-node motion container, while
preserving server, interface, world and ego 138. The first recovery loaded all nodes
but exited because its graph fixture omitted elastic_band_smoother; the complete
pre-crash probe graph corrected this verification error. Original parameters and
graph were verified in `recovery_original_20261025T072833_712800Z`. That owned
container then exited normally (code 0) before starting the optimized comparison
container in `recovery_optimized_20261025T073001_021114Z`. Its library maps prove
both optimized libraries were loaded, and parameters/graph remain identical.
No second interface or full stack was launched, and ego was never destroyed.
The recovery helper owns only this replacement planning process and stops it when
the existing interface disappears. The permanent fix selects libraries at normal
Main stack startup and does not depend on this one-off recovery helper.

## Accepted complete live runs

Both used the documented command, without any changes between attempts:

```bash
bash scripts/run_full_mission_main.sh mission --keep-parking-scene
```

| Metric | `mission_20261025T073303_094715Z` | `mission_20261025T073850_765021Z` |
| --- | ---: | ---: |
| Status | SUCCESS | SUCCESS |
| Configured max m/s | 11.11 | 11.11 |
| Physics / wall step s | .05 / .05 | .05 / .05 |
| Max trajectory target m/s | 8.723992 | 8.742529 |
| Max actual road m/s | 8.905550 | 8.918874 |
| Max engaged final header age s | 1.200000017 | 1.150000018 |
| Max engaged final receipt age s | .276423 | .258118 |
| 2413 RED stop remaining m | 1.889116 | 1.928802 |
| Same-route GREEN restart latency s | 1.250000019 | 1.400000021 |
| 2395 GREEN pass | verified | verified |
| Parking directions / final state | F/R/F/R / PARKED | F/R/F/R / PARKED |
| Parking final position error m | .199275 | .197521 |
| Parking final yaw error deg | .335907 | .149262 |
| Measured minimum clearance m | .549036 | .555474 |
| Collisions / RED violations / cleanup errors | 0 / 0 / 0 | 0 / 0 / 0 |

Both independent signal reports confirm restoration, UUID continuity, RED stop,
GREEN restart and 2395 pass. Each handoff confirms stable stop and road cleanup.
Measured gear transitions occur near zero speed with previous brake 1.0; measured
forward/reverse motion confirms all four segments. Final slot, stable goal hold,
barrier restoration and original smoother parameter equality all pass. Smoother
IDs were 9→10→11 and 11→12→13, retaining the same six remaps and max_vel-only
11.11 override. Full details and timestamps are in each immutable run directory
and `successful_live_summary.yaml` in the diagnostic evidence folder.

Between attempts, the existing Main `clean` command removed only the first run's
owned parked pair (`clean_20261025T073849_294791Z`, SUCCESS). The second pair is
retained as requested. Final read-only postflight verifies the same world/ego,
one interface, one motion container/planner, bridge READY, no mission/control
children remaining, and all three vehicles stopped with ego disengaged.

No full CARLA/stack restart was performed because the existing ego/interface had
to be preserved. Live acceptance used the recovered motion container with verified
library maps; startup-only launch selection is also covered by tests for explicit
overlay use and unchanged default environment. Existing startup, signal, speed,
NPC, parking and ReferenceTrajectory behavior/contracts remain protected.

## Archived run files

The paths below identify the original runs under the local `results/` directory. The [submission repository](https://github.com/Jeong-Yun-Kim/Programming_Project_Results) contains the selected December data.

[^local-1]: `results/trajectory_stale/20261025T065414_816715Z/historical_telemetry_tables.md`
