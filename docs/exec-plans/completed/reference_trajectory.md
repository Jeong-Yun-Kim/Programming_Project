# ReferenceTrajectory execution plan

## Goal

Provide an observation/conversion-only Python reference contract shared by
Autoware road trajectories and the accepted Hybrid A* reverse parking path.
No NMPC, alpha/beta scheduler, controller integration or ownership changes.

## Current road trajectory representation

`baseline_logger.py` and `baseline_manager.py` subscribe to
`autoware_planning_msgs/msg/Trajectory` on `/planning/trajectory`.
Pose quaternion is body heading; longitudinal velocity is signed. The logger
caches nonempty messages and uses global nearest-point lookup. Manager readiness
checks route UUID, goal proximity, trajectory stamp after route acceptance,
nearby geometry and nonzero velocity. Traffic validation checks stream freshness.
Inspect installed message definitions, producer timing/cropping and TF before
finalizing the adapter; local endpoints must never imply a mission final goal.

## Current parking trajectory representation

`hybrid_astar_parking.path_metadata()` and `split_directions()` already define
`[x, y, body_yaw, direction]`, segment IDs and shared cusp poses in both adjacent
segments. Direction labels incoming motion. Final sample is the parking target.
`ParkingFollower` uses the same segmentation and a local monotonic index search.
Accepted immutable fixture: stage E of
`configs/generated/validation/reverse_parking_live_20261011/`, F/R/F/R.

## Coordinate/frame semantics

ROS `map`, metres/radians, physical body heading, CARLA actor origin (not rear
axle). Existing parking conversion negates CARLA y/yaw. No additional transform
or reverse-yaw flip. Inspect road localization/TF to confirm the same origin.

## Unified schema

Frozen point/trajectory dataclasses: relative time, x/y/yaw, signed v_ref,
curvature, direction, segment_id, stop/cusp/final flags; trajectory ID/source,
frame, source stamp, timing provenance and separate optional FinalGoal metadata.
Validate finite values, monotonic timing, direction/sign and segment boundaries.

## Adapter architecture

New modules only. Reuse existing parking metadata without editing the producer,
follower or supervisor. Road adapter accepts real ROS messages with no ROS node
dependency. New offline validation command reads accepted evidence and writes a
new timestamped directory. Existing launch/controller paths remain untouched.

## Final-goal semantics

Independent FinalGoal with explicit identity, validity, pose, frame and target
speed. Parking requires explicit target metadata and matching terminal pose.
Road default has no final goal; signal/lead/planner/handoff stops and cropped
endpoints are never promoted. Path remaining distance is known only when the
actual final goal is explicitly bound to the planned path.

## Timing/resampling design

Parking: existing direction segmentation, stop at each cusp, deterministic
bounded acceleration/deceleration profile (cruise <= .85 forward / .55 reverse),
time parameterization then fixed-dt query. Curvature convention is body yaw
change divided by signed distance, computed within a direction segment only.
Time queries interpolate wrapped yaw and retain stops; horizon sampling stays
inside the explicitly selected segment. No time-based authorization to shift.
Projection context binds trajectory ID, segment and bounded progress search.
Road timing policy will follow inspected producer data, including zero-duration
messages and zero-velocity tails; never fabricate motion through a stop.

## Validation plan

1. Record baseline Git/user-change and protected-file hashes; baseline regression.
2. Focused generic, actual ROS message, road, accepted F/R/F/R, projection and
   final-goal/horizon tests, including degenerate inputs and yaw wrapping.
3. Python compile, entire `tests/` regression (including existing 209 baseline
   cases and pre-existing HUD work), project_support build and relevant package
   interface checks. Record existing failures/skips separately.
4. Offline conversion of accepted path into a new UTC artifact, including source
   hashes, full reference samples and summary. This is reference replay, not a
   new live parking-drive success. Read-only live observation if available;
   a new CARLA drive is unnecessary for an unconnected conversion library.
5. Recheck all protected hashes; document API, limits, evidence and outcomes.

## Protected behavior

Stock road, Autoware sources, reverse parking, Gear/Stop Supervisor, traffic
signals, NPC bridge, Demo HUD, historical evidence and completed plans.
Initial HEAD `1e5d677` on `main`. Existing tracked changes: README.md,
project_support package.xml/setup.py, install package marker, latest_build link.
Existing untracked AGENTS.md, .archify, Demo HUD config/docs/launch/modules/tests.
Preserve all. No tick, actor destruction, control publication or safety changes.

## Acceptance criteria

- [x] Common schema, signed speed/body yaw validation, shared curvature convention.
- [x] Road conversion, local/temporary stops distinct from actual final goal.
- [x] Parking profile/timing/fixed-dt sampling preserves F/R/F/R and three cusps.
- [x] Projection context prevents crossing/cusp segment jumps; planned-path s_g.
- [x] Final-goal-in-horizon helper excludes goals beyond the current segment.
- [x] Focused and all existing behavioral regressions pass with no new failures.
- [x] Python syntax and project_support build pass; skips/limitations documented.
- [x] New timestamped evidence and documentation; protected files unchanged.

## Progress

- 2026-10-14: read root AGENTS.md, checked status/branch/last five commits.
  Inspected parking segmentation/follower and road subscribers, existing
  projection helpers and accepted stage E path. Initial investigation ongoing.
- Baseline behavioral regression: 209 passed, no skips, two pre-existing
  pkg_resources warnings (tests/ plus project_support interface tests). Initial
  sandbox run had four HUD failures from DDS networking / ~/.ros write limits;
  approved execution outside the sandbox resolved all four. Default template
  copyright/flake8/pep257 checks are separate from these 209 behavioral cases.
- Confirmed installed TrajectoryPoint has pose, signed longitudinal velocity,
  acceleration_mps2 (absolute-motion convention), heading_rate_rps and Duration
  time_from_start. Header has ROS stamp/frame. Producer does not populate point
  durations in the inspected smoother/path optimizer; adapter accepts strictly
  increasing durations, otherwise all-zero timing gets explicit speed integration.
  Nonzero invalid timing fails. Zero-speed unreachable suffixes are excluded and
  labelled; start_index is explicit for behind-ego cached stops.
- Confirmed normal smoother local cropping and unconditional endpoint v=0 in
  node.cpp; prior full-route validation temporarily expanded and restored the
  smoother horizon. Road endpoint remains unbound even with external goal metadata.
- Confirmed actual CARLA pose publisher sends actor origin and state publisher
  copies it to map-frame Odometry / direct map→base_link TF. No odom intermediary
  or rear-axle offset in this running-stack implementation. Generic utility
  comments about rear-axle base_link do not override the actual publisher path.
- Added two unconnected library modules. Reused parking path_metadata/wrap and
  bounded the existing traffic_signal_mapping polyline projector. Fixed-dt
  resampling rounds stopped segment ends and cusp holds upward; it never mixes
  adjacent direction samples. Keep the original reference for exact path s_g.
- Protected baseline recorded for 341 pre-existing files under
  results/reference_trajectory/20261013T162025_963762Z/. Implementation and focused
  validation in progress; no existing source, controller or evidence edited.
- Focused tests: 58 passed, including actual installed Autoware ROS message
  classes, raw accepted stage E F/R/F/R geometry/body yaw, 3 shared stopped cusps,
  forward/reverse curvature sign, straight/wrap/duplicates, source timing,
  monotonic fixed-dt sampling, native time-origin preservation, stop suffixes,
  final-goal separation, crossing/cusp progress, full-path s_g and goal horizon.
  Artifact tests replay existing swept collision checks and confirm exclusive
  timestamped output plus immutable historical source hashes.
- New offline artifact:
  results/reference_trajectory/20261013T163355_076120Z/. Exact 647 points,
  105.0500353629 s, 62.6216943954 m. At dt=.10: 1,054 points, 105.3 s,
  62.6182332609 m; speeds [-.55,.85] m/s; curvature
  [-.2054407772,.2054407772] 1/m. Four segments / three cusps, one final flagged
  target sample. Raw and resampled swept paths both pass the unchanged saved
  collision map at .30 m planning margin. Historical source collision count 0;
  no new live-driving verdict. Summary contains source/config/code SHA256.
- Read-only live availability check: CARLA localhost:2000 connection refused;
  12 s observation on the current ROS domain received no trajectory or odometry.
  Saved live_availability.json. No stack/world was started or changed. This
  unconnected library is accepted on offline reference replay; live tracking
  remains a future controller-integration validation, not an asserted result.
- Full final command:
  `ROS_DOMAIN_ID=89 python3 -m pytest tests ros2_ws/src/project_support/test -q`.
  Result: 267 passed, 2 pre-existing template lint failures, 1 pre-existing
  copyright skip, 4 warnings. All original 209 behavioral regressions passed.
  Rechecking existing files while excluding the four new Python files reproduces
  the exact 5,506 flake8 / 44 pep257 findings; new files have zero findings.
  This distinguishes existing failures from task regressions without weakening
  checks or modifying protected/historical code.
- Python compile, task-file whitespace checks, package build and final repeated
  build after the time-origin metadata addition passed. A final compile command
  first used repository-relative paths from ros2_ws and failed to locate files;
  corrected working-directory invocation passed. Four pre-existing Autoware
  TensorRT/bevdet setup warnings remain visible; no missing packages changed.
- Updated docs/reference_trajectory.md with source inspection, frame/origin
  semantics, complete API, timing/profile choices, safety boundaries and limits.
  Protected after-check: all 341 initial tracked/untracked source/config/docs/
  evidence files unchanged. Required build regenerated install/log outputs,
  excluded from the content protection audit; user package/README/HUD work kept.
- Acceptance met: move this newly authored plan to completed. Existing completed
  reverse_parking.md and reverse-parking evidence remain byte-for-byte unchanged.
