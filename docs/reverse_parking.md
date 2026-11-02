# Reverse parking infrastructure

Status: **Stages A/B/C/D/E passed in Epic CARLA 0.9.16 on 2026-10-11**.
The completed plan is [reverse_parking.md](exec-plans/completed/reverse_parking.md).
No NMPC is implemented. Original forward fixtures, Stock controller, scene
geometry, historical evidence and local Demo HUD work are preserved.

## Goal geometry and direction

The realistic target is CARLA actor origin `(-87.929109, 58.954211)` in ROS map.
It is not the rear axle or bounding-box center. The existing final body yaw
`-3.135702273891` rad points into the slot. The closed end of that slot is in
that same inward direction; reverse entry from the existing open mouth requires
an outward final body heading.

`configs/parking/reverse_candidate_0136.yaml` is an explicitly **approved separate maneuver**, with
body goal yaw `0.005890379699` rad and the original slot inward axis unchanged.
The center, slot polygon, parked MKZ poses, barriers and road approach are
identical to the measured scene. The user approved this final body heading for
the reverse maneuver only. Existing defaults still execute
the original inward-target fixture.

Every planner sample remains `[x, y, body_yaw, direction]`, with direction +1/-1.
Reverse velocity is negative; body yaw is never flipped when gear changes.
The planner internally propagates the measured rear axle, converts back to
actor origin, and uses measured bbox offset for SAT footprint validation.

## Planning and cusp

Existing Hybrid A* supports signed primitives and analytic connectors. The
separate reverse maneuver enters the lot forward, plans a turnaround inside
it, then reverses into the same slot with the approved outward body heading.
The search generates four motion segments `[+1,-1,+1,-1]` and three cusps.
Their approximate lengths are 24.810, 5.008, 5.008 and 27.007 m. These shifts
are required by the confined turnaround; no direction change is inserted just
to satisfy a test. This is a feasible maneuver, not a globally optimal claim.

The reverse configuration uses `R_min * abs(yaw_error)` for the heading part
of the heuristic, where the measured minimum turning radius is 4.665548 m.
This guides the required 180-degree turnaround; the original 1.5 m heading
weight exhausted bounded searches. Legacy planners retain their original
heuristic. Primitive steering remains .55 rad, with unchanged reverse/switch
costs and collision margins.

Live failures exposed two geometry gaps. CARLA 0.9.16 uses Car/Truck semantic
labels while the old survey queried legacy Vehicles, omitting static parked
meshes. The corrected survey includes modern solid labels and excludes only
the measured ego duplicate. A separate complete collision-map fixture records
those objects. Historical fixtures and evidence are unchanged.

A second failure showed that the continuous approximately .15 m entrance curb
cannot be certified by 2D SAT checks. Perpendicular and oblique reverse-entry
attempts both contacted static.sidewalk. The final strategy crosses this curb
only during the validated forward entrance. Subsequent planning confines the
complete inflated body west of measured x=-57.790018; the runner also rejects
any measured reverse footprint outside that region. No sidewalk contact is
ignored. The planar model does not model suspension or general terrain
traversability, so every new maneuver still needs actual live validation.

`path_metadata()` supplies sample `segment_id`, `direction`, `is_stop`,
`is_cusp`, `is_final_goal` and segment lengths. Each shared cusp pose appears
in both adjacent segments. All forward/reverse edges and cusp sweeps retain
conservative SAT checking and .30 m planning margin; runtime margin is .10 m.
Clearance to static cars/trucks and both parked MKZs is additionally measured
with .025 m maximum corner steps and a conservative distance lower bound.

## Stop and gear supervisor

The existing `ParkingFollower` supplies control requests beneath the runner;
the CARLA interface remains the single actuator/tick writer during handoff:

`FOLLOW → BRAKE → SHIFT → FOLLOW → PARKED_HOLD → PARKED`

At a cusp, target signed speed becomes zero and brake is held in the measured
gear. Speed must remain **<0.08 m/s for 0.3 s** before SHIFT requests the next
gear. Feedback must match the requested gear while braked for **0.2 s** before
FOLLOW. Movement resets stop/confirmation timers. Missing confirmation fails
after 3 s; a feedback change in FOLLOW fails immediately. Nearness to the final
goal never bypasses this supervisor. CARLA ↔ ROS conversion is unchanged.

Final success requires position <=.20 m, yaw <=4 degrees, speed <=.05 m/s for
a continuous 1 s, complete body inside the slot, zero collision events, and
positive swept clearance. Existing stopping drift-abort bounds remain .30 m /
5 degrees. These are follower infrastructure criteria, not the future .10 m
NMPC research target.

The runner independently records physical signed displacement with actual gear
feedback; requesting reverse or reporting reverse gear alone cannot satisfy
reverse-motion acceptance. It also rejects any observed gear transition above
the stop threshold or without the preceding brake-held command.

## Commands and evidence

Offline Stage A (no CARLA motion):

```bash
python3 scripts/validate_reverse_parking.py \
  --maneuver-config configs/parking/reverse_candidate_0136.yaml
python3 scripts/validate_reverse_parking.py \
  --maneuver-config configs/parking/reverse_candidate_0136.yaml --start handoff_actual
```

The parking-only runner accepts the
explicit maneuver without changing its original default:

```bash
bash scripts/run_full_mission_parking.sh scene-drive \
  --maneuver-config configs/parking/reverse_candidate_0136.yaml \
  --output-dir results/parking/reverse_validation
```

Use an empty Epic server for isolated fixtures; `--load-town05` is only for an
empty server. Do not start a fixture over an existing road ego/interface.
After the isolated fixtures finish and their actors are cleaned, start one
Stock/NPC stack on the existing Epic server. Reuse that stack for D and E:

```bash
# Separate terminal; omit this if the same stack is already running.
bash scripts/run_full_mission_npc.sh stack rviz:=false

# D: Stock road + signal validation, then reverse parking.
bash scripts/run_full_mission_parking.sh scene-mission \
  --maneuver-config configs/parking/reverse_candidate_0136.yaml \
  --output-dir results/parking/reverse_validation

# E: after D passes, NPC + signal + road + reverse parking.
bash scripts/run_full_mission_npc.sh mission \
  --maneuver-config configs/parking/reverse_candidate_0136.yaml
```

The existing road manager performs its normal stopped reset between missions.
The wrappers forward the explicit maneuver only to parking; Stock road inputs
and controller settings are unchanged. The full-mission coordinator verifies
the actual target/config hash, physical motion in every segment, all measured
gear changes and the existing NPC/signal/parking acceptance reports.

New evidence is timestamped under `results/parking/reverse_validation/`:
`path.yaml`, `result.yaml`, and for live drives `telemetry.csv`, collision map
and simulator images. Result files distinguish PARKING_PATH, PARKING_DRIVE and
FULL_MISSION; offline success never implies a live drive succeeded. Source and
config SHA256 hashes accompany the reports. See the completed plan for exact runs.

The earlier partial-work bundle (including the historical forward-only run)
remains under
[`configs/generated/validation/reverse_parking_20261011/`](../configs/generated/validation/reverse_parking_20261011/evidence_index.yaml).
The new live acceptance bundle is
[`reverse_parking_live_20261011/`](../configs/generated/validation/reverse_parking_live_20261011/).
Its index maps each unchanged copy to its original local path and SHA256.
It retains failed trials separately from accepted B/C/D/E results, raw path
and drive telemetry, static collision maps, scene images, NPC and signal
reports, road logger CSV/JSON, independent audits, and test/build logs.
`minimum_clearance_m` in accepted drives means the conservative minimum over
the measured swept body and static cars/trucks plus both scene MKZs. Other
obstacles and slot boundaries retain the independent SAT checks and .10 m
runtime margin. Early failed reports only had planned clearance; they must not
be interpreted as measured collision-free drive clearance.
The regression count includes pre-existing local Demo HUD tests; that HUD work
is preserved separately and is not part of the reverse parking commit.

The existing HUD reads streamed actual gear and coarse PARKING/PARKED status.
Its files remain untouched. Detailed BRAKE/SHIFT/FOLLOW phases are recorded in
parking telemetry; they are not falsely presented as a new HUD feature.

## Validation and limitations

Corrected Stage A from the fixture approach passes with four motion segments
and three cusps, exact final body pose, complete slot containment and swept
vehicle clearance >=.553951 m; left/right MKZ .945864/.859607 m. Earlier
road-cusp and aisle proposals are retained as failure/history evidence and
are not accepted live paths. Stage B revalidation uses only the inside-lot
turnaround strategy.
Historical forward-only evidence remains unchanged. Re-running the original
inward-target fixture against the complete static map also passed: position
.199359 m, yaw .387146 degrees, speed .000014038 m/s, 1 s hold, collisions 0
and actual swept clearance .226544 m. Its unconstrained legacy search selected
`[F,R,F]` to clear the newly represented objects; this new run is not described
as forward-only. The original scene and target configuration are unchanged.

Stage B `20261011T132136_560803Z` passed: physical forward/reverse distance
28.737505/30.858491 m; three measured shifts below .000078 m/s, preceded by
.35–.40 s stable braked stop and .25 s actual-gear confirmation before throttle.
Final position .197908 m, yaw .063660 degrees, speed .000008201 m/s, 1 s hold,
valid slot, collisions 0 and actual swept clearance .562663 m. The independent
raw-telemetry audit and plot are in the session evidence directory.

All accepted live paths and drives reported SUCCESS, valid complete slot
footprints, continuous final hold >=1 s, positive measured swept vehicle
clearance, zero collisions, restored barriers and clean cleanup:

| Stage / run UTC ID | Physical reverse (m) | Position error (m) | Yaw error (deg) | Final speed (m/s) | Vehicle clearance (m) |
| --- | ---: | ---: | ---: | ---: | ---: |
| B / `20261011T132136_560803Z` | 30.858491 | .197908 | .063660 | .000008201 | .562663 |
| C1 / `20261011T132530_660920Z` | 30.858491 | .197908 | .063660 | .000008201 | .562663 |
| C2 / `20261011T132903_944939Z` | 30.858491 | .197908 | .063660 | .000008201 | .562663 |
| C3 / `20261011T133244_550118Z` | 30.858491 | .197908 | .063660 | .000008201 | .562663 |
| D / `20261011T134228_757140Z` | 30.870654 | .197596 | .265625 | .000014681 | .558890 |
| E / `20261011T135457_520579Z` | 30.870956 | .198949 | .121277 | .000009416 | .546113 |

Stage C repeats have identical measured starts, source/config hashes, vehicle,
weather and .05 s physics step, and distinct sequential frame ranges. Observed
metric spread is zero; these deterministic repeats do not establish robustness
to perturbed starts or conditions. Each repeat physically travelled 28.737505 m
forward and 30.858491 m reverse across all four segments.

D road run_016 and E road run_017 reached their goal and completed normal road
cleanup before handoff. D stopped for 1.25 s at .000002065 m/s; E stopped for
2.50 s at .000001447 m/s. Both signal validations report
TRAFFIC_SIGNAL_VERIFIED with clean restoration. E NPC run
`20261011T135452_498788Z` reports bridge, slowdown, stop, resume, three moving
background actors, SIGNAL, PARKING and FULL_MISSION all SUCCESS, collisions 0.

E's actual gear feedback transitions F→R, R→F, F→R occurred at
.000100643, .000075725 and .000062553 m/s. Pre-request braked standstill lasted
.35/.40/.40 s, followed by .25 s matching actual gear under brake before
throttle. The maximum speed bracketing any of the three E shifts was
.000263235 m/s (all accepted B–E runs <=.000272866 m/s). Final left/right MKZ
swept clearance was .932705/.890555 m; the overall .546113 m minimum includes
other static vehicles. Raw telemetry independently verifies these quantities.

Focused checks: reverse path/supervisor 32 passed, signal startup 25 passed,
reverse-mission/NPC 15 passed. Final full functional and installed-interface
regression: **209 passed**, no failures/skips, two existing pkg_resources /
mpl_toolkits deprecation warnings. Python/shell syntax and `git diff --check`
for authored code/config/docs passed. Immutable raw evidence retains its
original CSV CRLF and log whitespace; staged bytes match the indexed hashes.
The requested support-package build passed; sourcing Autoware still
prints four pre-existing missing TensorRT/bevdet setup warnings. Straight/curve
and route/logger/HUD regressions were included; separate new straight/curve
live drives were not performed. Existing Stock/interface/bridge source hashes
and all 88 protected fixture/history/HUD hashes are unchanged.

Final inventory confirms one Epic server, one interface, the same road ego
219 stopped, and no retained fixture/NPC actors. After parking releases
ownership, the unchanged disengaged Stock interface uses its idle gear/brake
(observed gear 1, brake .6). The parking hold and shifts are audited before
that release. An initial postflight diagnostic incorrectly expected the
parking brake command after release and the executable name `carla_ros`;
both the failed diagnostic and corrected ownership inventory are retained.

The maneuver is specific to the surveyed Town05 fixture. Live geometry is
rebuilt with actual parked actors before planning. A failed search, uncertain
steering response, gear mismatch or collision disagreement stops validation;
the target and clearance limits must not be silently relaxed.
The existing low-speed throttle/brake follower produces pulsed reverse speed
(Stage B maximum .612159 m/s). This work verifies direction/gear/stop/footprint
infrastructure; it does not establish ride comfort or the future .10 m NMPC
research accuracy target.

A fresh CARLA client's actor cache can be empty until the first streamed
snapshot. Stage D initially stopped before motion for that reason; the signal
test controller now waits with the existing `snapshot_ready` helper before
resolving the exact signal IDs. It never ticks the world. Five fresh-client
trials reproduced the race; exact map, signal mapping and freshness/restoration
checks were preserved. Normal logger teardown still prints the pre-existing
`ExternalShutdownException` after its successful CSV and cleanup result.

Future connection (not implemented): Hybrid A*/Autoware trajectory → reference
with signed speed and cusp stop flags → NMPC → existing stop/gear supervisor.
The current four-value actuator request and single CARLA writer remain the
execution boundary. A future tracker must preserve the supervisor's authority
to hold brake and require actual gear confirmation.

## Faster Main parking profile (2026-11-02)

The same explicit reverse maneuver config now selects a shared distance-based
speed envelope. Geometry, F/R/F/R and gear/stop/goal conditions remain unchanged.
See [parking speed profile and live results](parking_speed_profile.md). The tables
above describe historical .85/.55 m/s runs and remain immutable.
