# Shared road / reverse-parking reference contract

This is an **observation and conversion library**, not a controller. It does not
publish vehicle commands, subscribe automatically, advance simulation, select
gears, or modify the Stock/ParkingFollower/Gear-Stop execution paths. No NMPC,
alpha scheduler or beta scheduler is implemented.

## Inspected sources and current representations

The road topic is `/planning/trajectory`, with installed message type
`autoware_planning_msgs/msg/Trajectory`. Its header has ROS `stamp` and
`frame_id`; each `TrajectoryPoint` has:

| Field | Meaning used here |
| --- | --- |
| `pose.position`, `pose.orientation` | Map pose and quaternion **body heading** |
| `longitudinal_velocity_mps` | Signed target speed |
| `acceleration_mps2` | Installed message comment: absolute-motion acceleration, independent of forward/reverse; not copied into a signed acceleration field |
| `heading_rate_rps` | Available, but curvature is computed from geometry/body yaw for both adapters |
| `time_from_start` | Duration; use only when strictly increasing, retaining its original offset |

Installed definitions are under
`~/autoware/src/core/autoware_msgs/autoware_planning_msgs/msg/`.
`baseline_logger.py` caches nonempty messages and finds the globally nearest
point when odometry arrives. It does not independently expire that cached
trajectory. `baseline_manager.py` checks a new route UUID, route-goal proximity,
trajectory stamp at least 0.3 s after route acceptance, nearby geometry and
moving targets before engagement. Signal validation checks receipt freshness;
NPC validation additionally checks ROS stamp age (-0.1 to 2 s) and receipt age
(under 1 s). These existing behaviors are unchanged.

The installed velocity smoother `src/node.cpp` extracts around ego, resamples
using `post_*` limits, **sets the last velocity to zero**, then republishes the
input header. Normal mission output is a local horizon. Previous full-route
validation temporarily increased those limits and restored them; see
[full_mission_autoware_validation.md](full_mission_autoware_validation.md).
The inspected smoother/path optimizer do not populate point durations, so
all-zero timing must be supported. No live road message was available during
this task: CARLA port 2000 refused connection and a 12 s ROS observation received
neither trajectory nor odometry. Actual installed ROS message classes are tested.

Parking geometry is `[x, y, body_yaw, direction]`, where direction labels the
incoming motion. `hybrid_astar_parking.path_metadata()` / `split_directions()`
assign segment IDs and share each cusp pose between the two neighboring
segments. Both copies are stops/cusps; only the last parking target is final.
`parking_maneuver.py` generates the accepted maneuver without changing slot
geometry. `run_parking.py` saves this metadata and checks swept collision and
completion; `full_mission_parking.py` supplies surveyed slot/approach geometry.
`ParkingFollower` uses the same segmentation with local monotonic progress and
the measured stop/gear supervisor. All five implementations are unchanged.

## Frames, origin and signs

Both adapters use ROS `map`, metres, seconds and radians. This project's
`carla_ros.py:pose()` publishes the actual CARLA actor origin with ROS y/yaw
conversion; `carla_state_publisher.cpp` copies that pose into map-frame Odometry
with child `base_link` and publishes direct `map → base_link` TF. The active
baseline launch disables separate localization. There is no intermediate
`odom` transform in this path, and no rear-axle offset in these pose publishers.
This is established from the implementation, not from generic utility comments
that describe `base_link` as a rear axle. Parking evidence explicitly uses the
same actor origin. The follower's internal rear-axle calculation is separate.

References declare `reference_point='carla_actor_origin'`. No frame or origin
conversion is performed here. Wrong road/projection/goal frames are rejected.
Future vehicle state/model inputs must use the same origin, or perform an
explicit consistent conversion for both state and reference.

- `yaw`: physical body heading in both directions; never add pi for reverse.
- `direction`: +1 forward / -1 reverse, retained even at a stop.
- `v_ref`: positive forward, negative reverse, exactly zero at a stop.
- `curvature`: `d(body_yaw) / d(signed path distance)`, where signed distance
  is `direction * unsigned arc length`. Thus `direction * d(yaw)/ds` is the
  shared convention. Do not substitute geometric travel-heading curvature or
  assume an actor-origin value is exactly rear-axle bicycle steering curvature.

Curvature unwraps yaw locally, uses one-sided endpoint / centered interior
differences within each segment, and ignores nearly coincident repeated poses
(1e-6 m). Coincident positions with materially different headings are rejected
instead of generating unbounded curvature. Cusps are never differentiated
across. Straight, left/right curves, reverse curves and +/-pi wraps are tested.

## Python API

New modules: `project_support.reference_trajectory` and
`project_support.reference_adapters`. They can be imported without ROS or CARLA.

| Object | Fields |
| --- | --- |
| `ReferencePoint` | `t, x, y, yaw, v_ref, curvature, direction, segment_id, is_stop, is_cusp, is_final_goal` |
| `ReferenceTrajectory` | `trajectory_id, source, frame_id, points, stamp, final_goal, timing, speed_interpolation, reference_point, source_point_count, truncated_at_stop, time_origin_offset` |
| `FinalGoal` | `goal_id, x, y, yaw, target_speed, valid, frame_id` |
| `ProjectionContext` | `trajectory_id, segment_id, s` |
| `Projection` | `trajectory_id, nearest_index, segment_id, s, segment_s, cross_track_distance, remaining_segment_distance, remaining_path_distance, t` |

The dataclasses are frozen; points are an immutable tuple. Construction checks
finite values, strictly increasing time from zero, speed/direction/stop
consistency and shared stopped cusp transitions. `final_goal_valid` and `goal_id`
are properties of the separate goal metadata. A valid goal can exist without
being on this local path.

```python
from project_support.reference_adapters import road_reference, parking_reference
from project_support.reference_trajectory import FinalGoal

# ROS subscriber owned by a future consumer; this function has no transport.
road = road_reference(msg, start_index=current_source_index)

# Explicit accepted target, including the approved outward body heading.
goal = FinalGoal('reverse_candidate_0136', **maneuver['goal_pose'])
parking = parking_reference(path, trajectory_id=unique_path_revision,
                            final_goal=goal, dt=None)
fixed = parking.resample(0.10)

# active_segment must be selected by the existing stop/gear supervision logic.
hit = parking.project(x, y, frame_id='map', segment_id=active_segment)
hit = parking.project(next_x, next_y, frame_id='map', context=hit.context)
horizon = parking.sample_horizon(hit, dt=0.10, count=20)
sg = parking.remaining_to_goal(hit)
goal_visible = parking.goal_in_horizon(hit, dt=0.10, count=20)
```

`sample_horizon` returns `count` points including the current projection, so 20
samples at 0.10 s cover 1.9 s. It returns a tuple of ReferencePoint, with absolute
reference-relative `t`, not a new trajectory with its clock reset. No NMPC
horizon length is embedded in the library.

## Road adapter and timing

Road messages are snapshots. Default identity is a content hash including
header stamp, geometry/speed/time, start index and supplied goal metadata; a
new snapshot cannot accidentally reuse old projection context. Explicit IDs
are allowed, with uniqueness the caller's responsibility.

The adapter preserves body quaternion yaw and signed velocity, uses segment 0,
and never creates a cusp or final-goal flag. Zero velocities inherit the nonzero
direction, or `stopped_direction` for an entirely stationary message. A message
containing both positive and negative motion is rejected: that requires an
explicitly supervised maneuver rather than a silent direction switch.

Strictly increasing `time_from_start` values are rebased to zero; their original
first value is kept in `time_origin_offset`. Otherwise only an all-zero duration
array gets synthesized timing, `delta_t = 2*delta_s/(|v_a|+|v_b|)`. Nonzero invalid
timing is rejected. Header stamp remains the source timestamp for freshness,
not a synthesized execution start time. Native-time geometry interpolates
linearly; synthesized timing interpolates distance using the integrated linear
speed profile. Both unwrap yaw along the local edge.

Conversion retains the **reachable prefix** through the first stop after motion,
or the first of consecutive zero-speed points. The remainder is explicitly
reported by `truncated_at_stop`; `source_point_count` preserves the source count.
This avoids inventing finite travel across an all-zero signal/lead/planner tail.
For cached stops behind ego, a caller supplies `start_index` from its current
progress association. No route progress manager or global search across updated
road snapshots is introduced. A single stationary point is a valid held reference.
Empty messages fail, and callers must invalidate their old reference on failure.

`is_fresh(now, max_age, receipt_age=..., max_receipt_age=1., future_tolerance=.1)`
checks source ROS time plus caller-measured monotonic receipt age. Thresholds
remain the consumer's choice; nothing changes existing freshness checks.

## Parking profile and resampling

The adapter reuses `path_metadata()` and requires a separate valid FinalGoal
matching the terminal pose, heading and zero target speed. It inserts a stopped
start and stopped cusp copies without altering original poses. Existing
nondegenerate geometry is retained, with extra speed-profile breakpoints.

The no-config legacy `ParkingSpeedProfile` defaults to 0.85 m/s forward and 0.55 m/s reverse, matching
the original follower's cruise limits. It rejects higher cruise speeds unless the
explicit distance-based profile is provided. Each
segment gets a deterministic trapezoidal/triangular profile with acceleration
and deceleration 0.30 m/s², zero speed at both ends, and a nominal 0.50 s cusp
hold between segments. Short paths receive an intermediate speed breakpoint.
These are reference design parameters, not new measurements of achievable
vehicle acceleration or gear-shift duration.

The Main reverse maneuver now explicitly loads
`ParkingSpeedProfile.from_config(maneuver)` from `parking_speed` in
`configs/parking/reverse_candidate_0136.yaml`. Pass that same object as `profile`
to `parking_reference` and `ParkingFollower`; neither infers speed from geometry.
The replay validator and live runner do this automatically. The shared envelope
caps F/R at 1.50/1.00 m/s, uses .60 m/s² acceleration/deceleration and preserves
signed speeds, physical yaw, cusp copies and stopped final metadata. See
[parking speed validation](parking_speed_profile.md). Historical numbers below
remain the original .85/.55 replay, not results of the updated validator.

`parking_reference(..., dt=None)` retains exact geometry/timing;
`parking_reference(...)` defaults to fixed 0.10 s sampling. `resample(dt)` samples
each motion segment using its own profile clock, rounds stopped arrivals and
the stationary cusp hold upward to the global dt grid, and retains both cusp
copies. It may add less than a tick at each rounded arrival/hold. It never blends
forward and reverse samples. Too-coarse dt that erases a stopped-to-stopped
segment's motion is rejected. For a moving local road endpoint, the last partial
tick is cropped; queries beyond that endpoint raise rather than fabricate a stop.

Retain the exact reference for exact geometric distance/progress. Resampling is
a polyline approximation: accepted stage E loses about 0.00346 m of polyline
length. Its swept collision check passes the saved **0.30 m planning margin**.
That offline check is not evidence of a new physical drive or live obstacle map.

## Progress, final-goal separation and future NMPC connection

Projection reuses `traffic_signal_mapping.project()` on an explicitly selected
segment and a clipped progress window (default 0.25 m behind / 5 m ahead).
Initial projection on a multi-segment path requires a segment. A context locks
both trajectory revision and segment; a mismatch raises. No global fallback is
used if the bounded cross-track distance exceeds 1.5 m. Cross-track distance is
nonnegative; `s` always increases along planned traversal, including reverse.
Initial association at a self-crossing remains the caller's responsibility;
continuous context prevents the tested remote crossing jumps.

`sample_horizon()` stays in that segment and holds its zero-speed endpoint even
if arbitrarily much time remains in the requested horizon. Advancing to the next
segment requires the consumer to confirm stop and **measured actual gear**, then
explicitly reset projection context with the new segment. The nominal cusp clock
is never permission to shift or begin tracking.

`remaining_to_goal()` returns the unsigned **planned-path** remaining length
through every F/R segment, or `None` when the actual goal is not explicitly bound
to the path. `remaining_path_distance` alone describes the local path endpoint
and must not be interpreted as goal distance. Road FinalGoal metadata—even at
matching endpoint coordinates—does not bind a local horizon to a mission goal.
The investigated route channels (`LaneletRoute.goal_pose/uuid`, manager request
and accepted completion target) may describe a road-to-parking handoff, so none
is automatically promoted to the final mission target here.

`goal_in_horizon()` requires an explicit terminal binding, the current segment
to be the actual final segment, and the goal's time to be covered by the samples.
A signal stop, lead-vehicle stop, temporary planner stop, handoff, cusp or cropped
endpoint cannot satisfy it. This is an interface for future beta logic, not beta
logic itself. Future NMPC can consume `sample_horizon()` after state/frame,
freshness, collision and gear supervision; it must continue to respect those
external safety decisions.

## Validation and evidence

Reproduce the offline artifact without touching any historical evidence:

```bash
python3 scripts/validate_reference_trajectory.py
```

The command creates a new UTC directory with `exist_ok=False` and exclusive file
creation. It reads accepted stage E `path.yaml`, `result.yaml`, `collision_map.yaml`
and the explicit reverse maneuver config. It records source SHA256 values,
source collision verdict, full exact and sampled references, profile parameters,
directions/cusps and swept checks. It does not run CARLA.

Accepted replay artifact:
`results/reference_trajectory/20261013T163355_076120Z/`.

| Measurement | Value |
| --- | --- |
| Source | accepted stage E, `reverse_parking_live_20261011` |
| Directions / cusps | F/R/F/R / 3 (two boundary copies per cusp, plus held samples) |
| Exact points / duration / path length | 647 / 105.050035 s / 62.621694 m |
| Fixed points / dt / duration | 1,054 / 0.10 s / 105.3 s |
| Signed speed range | -0.55 to +0.85 m/s |
| Curvature range | -0.205441 to +0.205441 m⁻¹ |
| Final target | (-87.929109, 58.954211, body yaw 0.00589038), stopped |
| Final flagged sample count | 1 |
| Source / resampled swept path | PASS / PASS at saved planning margin 0.30 m |
| Historical source collision count | 0; no new live drive claimed |

Build/test/protection logs are under
`results/reference_trajectory/20261013T162025_963762Z/`. Baseline behavioral
regression: 209 passed, no skips, two existing pkg_resources warnings. Focused
reference tests: 58 passed, including installed ROS message classes and the
artifact's swept collision replay. `py_compile`, new-file flake8/pep257 and
`colcon build --packages-select project_support --symlink-install` passed.
Full final regression: **267 passed**, **2 existing template lint failures**,
**1 existing copyright skip**, 4 warnings. The original 209 behavior cases and
all 58 new cases pass. Excluding the four new Python files reproduces exactly
the same 5,506 flake8 findings and 44 pep257 findings; those four files have zero
findings under the same tools. Logs include `full_regression_with_lint.txt`,
`preexisting_lint_only.txt`, `lint_comparison.json` and `new_files_final_lint.txt`.

Template repository-wide flake8/pep257 failures predate this change; historical
files are intentionally not reformatted. Template copyright test is already
marked skipped. Initial sandbox-only HUD failures (DDS and ~/.ros log access)
were resolved by the authorized ROS regression run outside the sandbox.
Autoware setup also prints four pre-existing missing TensorRT/bevdet local setup
warnings. None is suppressed or changed. A hash comparison of 341 pre-existing
tracked/untracked files found no changes; generated install/log outputs are
excluded because the requested package build updates them.
