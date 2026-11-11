# Main Full Mission

This is a separate development/demo entry point. The existing NPC mission remains
the obstacle-interaction validation scenario; its runner, validator, bridge and
historical evidence are unchanged. The original Stock entry point below retains
its behavior. Common NMPC and the context-policy validation entry point are
documented in [Context-Adaptive NMPC](context_adaptive_nmpc.md), including the
current live acceptance status and explicit weight-mode command.

```bash
# Start Epic CARLA first. Start exactly one interface/stack in terminal 1:
bash scripts/run_full_mission_main.sh stack --rviz false

# Terminal 2, after the stack is ready:
bash scripts/run_full_mission_main.sh mission
# Optional: retain the two parked MKZs after successful parking:
bash scripts/run_full_mission_main.sh mission --keep-parking-scene

# Remove only the retained parked pair recorded by a main mission:
bash scripts/run_full_mission_main.sh clean
```

The route is START → normal road/curves → 2413 RED stop → GREEN restart → 2395
GREEN pass → Parking Approach stop → existing road-to-parking handoff → Hybrid A*
F/R/F/R → reverse PARKED. Clean never destroys ego or an unowned vehicle. A retained
pair must be cleaned before the next mission. The separate stack remains running
for repeated missions; the existing road manager owns its stopped reset.

`configs/full_mission_main.yaml` is the single source for the 11.11 m/s road
ceiling, 0.05 s wall step, traffic enabled, NPC disabled and reverse maneuver path.
The main CLI rejects enabling NPCs, disabling signals, changing timing, speeds
above 40 km/h, and unrecognized arguments. It reuses the parking stack and mission
shell stages. Optional `PARKING_MISSION_LOG_DIR` and
`FULL_MISSION_SIGNAL_RESULTS_DIR` only isolate this run's outputs; old entry point
defaults are unchanged. READY uses Ubuntu `grep`, with an executable regression
that runs the real coordinator with no `rg` on PATH.

## Speed override

The installed Autoware smoother `src/node.cpp` accepts `max_vel` in `onParameter`,
but the constructor also initializes `external_velocity_limit_.velocity` and
`max_velocity_with_deceleration_`. The callback does not update those values.
`applyExternalVelocityLimit()` still applies this initial cap without a new external
limit. A successful parameter response/readback alone is insufficient.

Live stopped probe confirmed runtime readback **11.11**, while
`/planning/scenario_planning/current_max_velocity` remained **4.170000076 m/s**.
The project-owned helper therefore reloads the same component with only `max_vel`
changed. The limit then reports **11.109999657 m/s**. It reads the six exact remaps
from the installed launch and checks them against the live node endpoints, snapshots
every original parameter, reloads, and compares every parameter against the
expected max_vel-only change. On success, error or SIGINT/SIGTERM it stops its child
mission, waits for disengagement/stationarity, then reloads the original parameters.
Original, main, readback and restored YAMLs plus remaps are saved per run.
No Autoware source or installed file is edited.

Unchanged comfort/safety settings include normal acceleration +/-1 m/s², normal
jerk +/-1 m/s³, enabled lateral acceleration limit, lateral limits [1,1,1,1],
and enabled steering rate limits. The final trajectory can remain below the ceiling
because of curves, signal stops, horizon and other upstream limits. Parking uses the explicit reverse maneuver speed configuration: forward <=1.50 m/s,
reverse <=1.00 m/s, with cusp braking and final precision slowdown. See
[parking speed validation](parking_speed_profile.md) for measured execution limits/results.

## Ownership, safety and evidence

The existing CARLA interface is the sole tick/control owner. Main helpers never
tick, change world settings, or drive a CARLA vehicle. The main observer owns one
collision sensor and can request disengagement on failure. The existing signal
controller owns its temporary signal override/restoration; the existing parking
runner owns its parked pair, sensors, barrier changes and ownership requests.
No NPC fixture, bridge or validation node is started. Inventory and ROS graph checks
reject those nodes and any road vehicle other than the existing ego. The existing
parking scene still creates and validates both stationary MKZs after handoff.

Every invocation creates `results/main_full_mission/<stage>_<UTC timestamp>/`.
Mission output contains original config/source hashes and source copies, stack/run
logs, signal report/CSV, original Stock road logger files, parking path/gear/motion/
collision/clearance evidence, `road_telemetry.csv`, `actor_inventory.jsonl`, and
`road_reference.jsonl`. Previous evidence is never reused as acceptance for a new run.

Telemetry records ROS simulation time and CARLA elapsed time separately. The
interface's `GameTime` clock starts at interface startup; it does not share the
CARLA world's elapsed-time origin. ROS trajectory stamps are compared only with
ROS simulation time. CTE/yaw use the existing HUD/baseline-compatible calculation.
Target velocity is the nearest trajectory point; full-message maximum and upstream
stage maxima are separate columns. Moving average uses simulation-time weighting
above 0.3 m/s. Signal approach speed is sampled near 30 m before the front-bumper
stop line; arrival is the first sample within 2 m of Parking Approach. Existing
signal/parking reports remain the authority for safe stop, restart, UUID, final
pose, gear confirmation, collision and clearance acceptance.

Read-only `road_reference()` snapshots retain signed velocity, body yaw, curvature,
stop flags and local-endpoint-not-final-goal semantics at the higher speed. The
existing Demo HUD remains a separate read-only client; its numerical target-speed
and tracking definitions are reused. The future NMPC connection remains
`/planning/trajectory → road_reference() → ReferenceTrajectory` and the parking
adapter plus existing stop/gear ownership supervisor.

## Validation status

The [execution plan](exec-plans/completed/main_full_mission.md) is complete after
two live full missions and verified cleanup. Broad regression: **262 passed, no skips**,
including existing NPC, signal, reverse parking, ReferenceTrajectory and HUD tests.
Python compilation and shell syntax passed. No ROS package source changed, so no
package rebuild was required. The initial sandbox run had four environment-only
HUD failures (DDS network and ROS log permissions); all four passed outside that
sandbox. Existing missing TensorRT/bevdet setup-file warnings and two dependency
deprecation warnings remain visible. A subsequent cleanup cache verification fix
passed all **26 focused main tests**, compilation and shell syntax checks.

New immutable evidence is collected under
[`main_full_mission_live_20261024T161213Z`](../configs/generated/validation/main_full_mission_live_20261024T161213Z/).
It includes the two early aborted observer trials separately from successful runs.
Neither an accepted ROS parameter set nor an offline path was counted as live
mission success. The independent audit checks raw actor inventory, constant route
UUID, signal freshness, straight-segment target/actual speeds, reference semantics,
physical segment distances, actual gear transitions and exact parameter restoration.

The first complete run, `mission_20261024T160513_664423Z`, passed with target peak
8.723732 m/s and actual peak 8.890708 m/s, both on the straight between curves.
The RED stop was 1.940430 m before the line, GREEN restart 2.35 s, and 2395 crossing
5.574507 m/s. Parking final error was .198261 m / .019836 degrees, measured swept
clearance .533519 m, collision count zero, and three brake-held measured shifts.
The pair was removed by the original parking runner; ego was retained.

The road ceiling and observed speed are different quantities. Path optimizer and
smoother input maxima were 13.888889 m/s while smoother output peaked at 8.723732.
Thus the upstream map/planner supply was above the configured main ceiling, and
the final lower reference was formed in the smoother. The 237.523 m route has
curves at s=46–85.704 and 155.647–209.614 m, a RED stop near s=93 m, and a final
stop. With unchanged normal acceleration/deceleration of 1 m/s², acceleration from
rest to 11.11 alone needs about 61.7 m before allowing braking distance and jerk.
The straight after RED is only about 63 m before the next curve. These geometry,
stop and comfort constraints explain why a 40 km/h ceiling does not imply cruising
at 40 km/h. Individual filter contributions were not isolated by disabling them.
The optional motion-velocity diagnostic topic produced no samples; the observed
smoother input/output pair is the evidence for this stage-level comparison.

Parking **profile caps** remain .85/.55 m/s. Physical follower speed can briefly
overshoot: the first run's actual reverse maximum was .610292 m/s (the protected
historical stage E already measured .607430). This task does not claim a hard
physical .55 m/s limiter, nor change the existing parking controller to impose one.
The standard final parking tolerance remains .20 m / 4 degrees; this is not a
claim of achieving the future NMPC precision target.

Final repeat `mission_20261024T161012_655563Z` used `--keep-parking-scene` and passed:

| Measurement | Observed value |
| --- | ---: |
| Configured road ceiling | 11.11 m/s |
| Maximum trajectory target | 8.725792 m/s |
| Maximum actual ego speed | 8.983789 m/s (32.342 km/h) |
| Average moving speed (engaged, >0.3 m/s) | 4.860502 m/s |
| 2413 approach near 30 m | 4.856663 m/s |
| 2413 stop-line remaining / RED violation | 1.895685 m / false |
| GREEN restart latency | 1.65 s |
| 2395 crossing speed | 5.552903 m/s |
| Parking Approach first arrival within 2 m | 1.892771 m/s |
| Handoff speed / stable stop duration | 0.000001215 m/s / 3.65 s |
| Parking directions / actual gear changes | F/R/F/R / 3 |
| Final parking position error / yaw error | .199679 m / .352805 degrees |
| Final parking speed / hold | .000008744 m/s / 1.00 s |
| Collision count / conservative swept clearance | 0 / .541296 m |

The final road inventory contains 68 samples with ego only, and 113 successful
read-only reference snapshots with no conversion errors. The independent audit
confirms high target/actual speeds on the straight itself. Actor IDs 153 and 155
were retained only after PARKED, then removed by main `clean`; ego ID 138 remains.
CARLA returns destroy acknowledgement before its streamed actor list updates.
The first cleanup report captured that stale list; the corrected cleaner waits
for an existing-interface frame and verifies ID disappearance. A subsequent live
clean confirmed ego only and idempotent removal, with a separate raw-evidence audit.
The CARLA server and original interface remain running, preserving ego.

The [evidence index](../configs/generated/validation/main_full_mission_live_20261024T161213Z/evidence_index.yaml)
records source origins and SHA256s. `normal_cleanup` and `retained_scene` are the
accepted runs; the observer aborts and initial stale cleanup snapshot are explicitly
separate. The final-source directory includes the cleanup-only verification fix
and missing-telemetry summary guard added after the driving runs. No control,
signal, reference or parking behavior changed in that final cleanup/report edit.


## 2026-10-25 trajectory freshness follow-up

The startup fix is preserved. The subsequent active-driving planning-age blocker
is resolved by selecting two tested, identical-source `-O2` planner plugins only
at Main stack startup; no thresholds or speeds changed. Two complete repeated
live missions passed, including signals and F/R/F/R/PARKED with zero collisions.
See [diagnosis, build prerequisite and evidence](main_full_mission_trajectory_stale.md)
and the [completed combined plan](exec-plans/completed/main_full_mission_startup_race.md).
