# Parking speed profile — 2026-11-02

The Main reverse maneuver uses `parking_speed` in
`configs/parking/reverse_candidate_0136.yaml` as its speed source. Geometry,
Hybrid A*, F/R/F/R, the outward body goal, slot and both MKZs are unchanged.
No road, signal, startup, stale-trajectory, NPC, HUD, Autoware or NMPC logic changed.

| Parameter | Previous | New explicit reverse profile |
| --- | ---: | ---: |
| Forward target cap | .85 m/s | 1.50 m/s |
| Reverse target cap | .55 m/s | 1.00 m/s |
| Reference acceleration/deceleration | .30/.30 m/s² | .60/.60 m/s² |
| Follower target slew | no explicit limiter | .60/.60 m/s² during FOLLOW |
| Cusp slowdown | `.6*(distance-.12)`, .12 crawl floor | at least 1.5 m; 1.875 m forward |
| Final slowdown / precision | shared endpoint taper | 1.5 m / .35 m/s |

`parking_speed.py` owns validation and the shared continuous distance envelope.
Squared speed is piecewise linear in remaining distance, bounding spatial
braking by .60 m/s². Forward stopping distance is 1.5²/(2*.6)=1.875 m, so the
configured 1.5 m minimum is extended. Final reverse speed tapers from 1.00 at
1.5 m to .35 at .5 m, then retains precision speed until the terminal braking
bound takes over. Every reference cusp and terminal has v_ref=0; body yaw and
sign conventions are unchanged. Reference generation retains every original pose
and adds profile knots, without replanning.

The follower uses its existing measured distance to the segment endpoint and
.12 m stopping allowance (therefore begins braking .12 m earlier), while the
reference uses geometric path distance to the exact endpoint. The time slew
starts only after the existing actual-gear confirmation. Safety BRAKE/SHIFT and
PARKED_HOLD still immediately command zero target/full brake; the .60 target
slew is not a restriction on emergency or supervised stopping. No new controller
or gear supervisor was introduced. Legacy no-config callers retain their old
profile and behavior. New reference consumers must pass `from_config(maneuver)`.

The measured stop gate remains speed <.08 m/s for .3 s, actual requested gear
under brake for >=.2 s, and no next-segment throttle before confirmation. Goal
entry remains <=.20 m / 4 degrees, with the original stationary hold/slot checks.
Live acceptance here is stricter: <=.25 m, <=1 degree, clearance >.50 m, collision 0.

## Measured results

Existing parking-only Stage B/C baseline: **171.150 s**, measured from first to
last control telemetry sample (includes stop/shift/final hold, excludes planning
and screenshots). Recent historical Main parking durations: 171.300 and 175.050 s.
The old follower did not enforce .30 m/s²; that was only the reference design.

| New parking-only run UTC | Time | Reduction vs Stage B | Position | Yaw | Clearance | Collision |
| --- | ---: | ---: | ---: | ---: | ---: | ---: |
| 20261102T083245_533253Z | 85.750 s | 49.90% | .196171 m | .060913° | .560221 m | 0 |
| 20261102T083444_951494Z | 85.750 s | 49.90% | .196171 m | .060913° | .560221 m | 0 |

Both physically executed F/R/F/R and reached PARKED. All 628 planned path samples
(x/y/body yaw/direction) exactly match the historical Stage B path. Per-segment times were
32.10 / 10.00 / 9.30 / 34.35 s, including the segment's supervisor/hold phases.
The three actual gear transitions had bracketing speeds .000514 / .000347 /
.000578 m/s, each preceded by .35 s braked standstill. Confirmed gear holds were
.20 s (request-to-confirmation .25 s).
Identical fixture starts produce deterministic repeats; this is not a claim of
robustness across perturbed starts.

Forward target/actual maxima: **1.500 / .914931 m/s**. The existing .30 throttle
limit constrains achievable forward speed, so the reference cap is not a claim
of reaching 1.50 physically. Reverse target/actual maxima: **1.000 / 1.008635 m/s**,
peak-over-target-max .008635 m/s. Maximum contemporaneous FOLLOW target excess
was .023987 forward / .074425 reverse; no >.10 m/s excess episode occurred.
Original throttle/brake gains and steering logic are retained. Each result also
records instantaneous excess and its longest >.10 m/s duration for inspection.

Main Mission **SUCCESS / PARKED**:
`results/main_full_mission/mission_20261102T083932_783807Z/`.
Parking telemetry duration **118.950 s**, versus the latest retained-scene Main
baseline **175.050 s**: **32.05% reduction** (30.56% versus the other 171.30 s Main
baseline). Segment times: **32.20 / 13.35 / 8.35 / 65.05 s**. Target/actual maxima:
forward **1.500/1.116856**, reverse **1.000/.862383 m/s**. Both peak-over-target-max
values are zero; contemporaneous FOLLOW excess maxima .033688/.077802 m/s, with
no >.10 m/s episode. Final position **.189080 m**, yaw **.056824 degrees**,
measured swept clearance **.548852 m**, collision **0**. The matched old Main
baseline had .199679 m / .352805 degrees / .541296 m clearance.

Three F→R→F→R gear transitions were brake-held at bracketing speeds
**.000371/.000394/.000696 m/s**. Pre-request stable stops were .40/.35/.35 s;
each actual-gear hold was .20 s, request-to-confirmation .25 s. Handoff was
stationary for **3.70 s** at 7.65e-8 m/s after normal road cleanup. Signal 2413
stopped **1.957 m before the line**, held 2.0 s, then crossed GREEN; 2395 passed
GREEN, red violations 0. The original road ceiling 11.11, physics/wall step .05,
signal/freshness checks and road speed override/restoration remained intact.
Both parked MKZs and stopped ego are retained as requested; the Main stack and
Epic server remain running.

Important execution limitation: the installed, protected CARLA interface's
`parking_control()` still brakes at actual forward >1.2 / reverse >.8 m/s.
Read-only inspection confirmed this in `autoware_carla_interface/carla_ros.py`
(lines 757–767); no Autoware source/install changes were made. This guard explains
why integrated reverse cruise pulses and takes longer than the direct fixture.
The new caps are **reference targets**, not a claim of achieving continuous
1.50/1.00 m/s. Removing that protected interface limit is outside this task.
Existing low-speed throttle/brake pulsing also remains; this is not a comfort
controller redesign. Precision and time acceptance both pass with it retained.

The first Main attempt, `mission_20261102T083725_264227Z`, safely failed before
parking on the unchanged trajectory header-age check (2.0 s). Full regression
was running concurrently. A repeat after tests ended passed without changing
any road/planner/freshness code or thresholds. Concurrent load is a plausible
contributor, not a proven sole cause. Both attempts and cleanup logs are retained;
one successful Main run does not establish repeated road-timing robustness.

## Reproduction and evidence

On an empty Epic CARLA 0.9.16 server (the documented fixture owns its temporary
actors/settings; never run it over a road ego):

```bash
bash scripts/run_full_mission_parking.sh scene-drive \
  --maneuver-config configs/parking/reverse_candidate_0136.yaml \
  --output-dir results/parking_speed/live
# Repeat, then start the documented single Main stack:
bash scripts/run_full_mission_main.sh stack --rviz false
bash scripts/run_full_mission_main.sh mission --keep-parking-scene
```

Parking-only raw evidence: `results/parking_speed/live/<UTC>/` (result, path,
telemetry, reference, collision map, images). Independent baseline/new telemetry
audit and test logs: `results/parking_speed/20261102T082932_790575Z/`.
Offline reference replay: `results/parking_speed/reference/20261102T083417_237527Z/`
(F/R/F/R, three stopped cusps, swept collision PASS, 64.0 s nominal sampled clock;
this reference clock is not the measured 85.75 s execution time).

Tests: original parking/reference baseline 96 passed; 14 additional speed tests.
Full regression: **354 passed, 2 existing template lint failures, 1 existing
copyright skip**, 4 warnings. No tests were removed or newly skipped. New profile,
new tests, reference adapter and replay script pass targeted flake8/pep257.
Existing flake8 counts in parking_control/run_parking are unchanged at 15/101;
existing repository style failures are not hidden. The package build and Python
compilation pass. Four pre-existing Autoware TensorRT/bevdet setup warnings remain.
Source hashes verify that protected planner/road/signal/startup/stale/NPC/HUD code,
geometry fixtures and historical results did not change. Baseline setup without
sourcing ROS initially failed collection; the correctly sourced 96-test baseline
and full regressions above supersede it, with the initial log retained.

Future work: Common Kinematic NMPC Core consumes this same signed reference,
while keeping external gear/stop/collision supervision. No NMPC is implemented.

GitHub evidence bundle: [parking_speed_live_20261102T085120Z](../configs/generated/validation/parking_speed_live_20261102T085120Z/README.md).
The Main entrypoint referenced above belongs to pre-existing local work and is
not included in the parking-speed-only commit.
