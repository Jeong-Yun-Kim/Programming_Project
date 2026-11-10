# Common Kinematic NMPC Core and ROS2 Shadow Mode

## Goal
Implement one ROS-independent kinematic NMPC core and a road-only 10 Hz observer.
Stock MPC/PID continues actual road control; the existing parking follower retains
parking control. No actuator/engage/gear publications, mux, takeover, alpha/beta,
adaptive scheduling or Fixed NMPC comparison experiment.

## Protected baseline
User-verified Epic CARLA Main mission: no NPC, 11.11 m/s ceiling, physics/wall
step .05 s; 2413 RED stop/GREEN restart, 2395 GREEN pass, no RED violations;
F/R/F/R parking at F/R <=1.50/1.00 m/s, cusp/final slowdown, PARKED, collision 0,
approximately .19 m/.06 deg final error and .55 m clearance; 354 regression passes.
Preserve existing uncommitted Main/signal/startup/stale changes, all reference,
parking, HUD and historical evidence. Initial hashes/status saved separately in
the timestamped `results/nmpc_shadow/` audit directory.

## Current ReferenceTrajectory contract
Read root AGENTS.md, reference_trajectory.py, reference_adapters.py and their docs.
Frame map; actor-origin pose; physical body yaw; signed speed and signed-distance
body curvature. Explicit segment/cusp/stop/final flags, FinalGoal and
goal_in_horizon remain unchanged. sample_horizon includes the current projected
point: count=N+1=21 spans 0..2 s. Moving local endpoints cannot be extrapolated.
Use ProjectionContext within a snapshot; reset on snapshot identity changes.
Read main launcher/telemetry, baseline logger/manager, HUD and parking speed docs.

## Solver dependency audit
System /usr/bin/python3 has no CasADi. Existing requirements.txt uses pip packages;
ROS/Autoware are sourced externally. Investigate a repository-local isolated
venv with system-site-packages and pinned CasADi, without changing system Python
or ~/autoware. Verify IPOPT availability before core implementation. No alternate
solver without reporting a blocker. Official CasADi nlpsol documentation consulted.

## Architecture
Separate nmpc/{data,config,model,weights,solver,reference,shadow,evidence} and
nmpc_shadow_node ROS adapter. Separate opt-in launcher; protected mission stays
unchanged. All application publishers restricted to shadow status/predicted path.

## Vehicle model
Forward-Euler kinematic bicycle: X+=dt*v*cos(psi), Y+=dt*v*sin(psi),
psi+=dt*v/L*tan(delta), v+=dt*a. Repository configs/carla.yaml currently says
L=2.8605 m (different from the user's provisional 2.79); inspect installed
Autoware steering/acceleration/rate settings before selecting limits.
Actor-origin approximation is explicit; do not silently reinterpret coordinates.

## State / input
x=[X,Y,physical body yaw,signed v], u=[signed a,front tire delta]. Reverse v<0;
never add pi. Previous measured acceleration/steering when fresh, otherwise
explicit zero initialization metadata, never label initialization as measurement.

## Prediction horizon
dt=.10 s, N=20, x[0..20], u[0..19], references[0..20]. Configurable.

## Cost formulation
Body-reference lateral error, atan2(sin,cos) yaw error, signed speed error;
acceleration/steering effort, jerk/steering-rate smoothing including u_prev;
fixed lateral/yaw/velocity terminal tracking at N. No final-goal boost.

## Constraints
Signed velocity bounds, acceleration bounds, tire steering angle and rate bounds.
Audit authoritative configs and record provenance. No collision or controller
supervision is replaced by this optimization.

## Weight architecture
Frozen NMPCWeights separate from solver, injected per solve. Fixed initial
engineering weights, not yet tuned. No alpha/beta fields or scheduling logic.

## Warm start
Shift previous state/control solutions one step, repeat terminal entries.
Reset on trajectory/segment change, localization jump, previous failure,
invalid/stale input, and time discontinuity.

## Failure handling
Distinguish missing/stale state/reference, invalid reference, NaN/Inf,
infeasible, iteration limit, numerical failure and timeout. Failures only create
diagnostics; no fallback controller. Serialize solver calls; track overruns.

## ROS Shadow Mode
Read /localization/kinematic_state and /planning/trajectory via road_reference,
then project/sample_horizon. Read measured input and Stock command topics.
Use ROS header ages and monotonic receipt ages separately, matching Main's
independent 2 s reference watchdog. Require explicit ROAD_DRIVING; latch inactive
at handoff. Publish JSON status and map nav_msgs/Path only.

## Offline validation
Deterministic straight/offset/heading/positive-negative curve/stop/reverse/yaw wrap,
constraints, 21/20 indexing, Euler consistency, warm/reset, invalid inputs,
freshness and publication isolation tests. Repeated cold/warm benchmark with
mean/median/p95/max. Run existing 354 behavioral cases and document pre-existing
template lint failures separately. Compile, colcon build, diff check.

## Live validation
After offline passes, assess availability of Epic CARLA + ROS stack. Create a
fresh timestamped directory for every attempt. Run unchanged Main mission with
separate shadow observer. Require START/straight/curve/2413 approach-stop-restart/
2395/Parking Approach coverage, road inactive after handoff, full PARKED,
collision/RED 0, gear safety, clearance and no planning stale regression.
Record solver.csv/summary.yaml, Stock commands when available, source/config
identities, measured CPU, receipt/header ages, overrun and missed cycle counts.

## Performance targets
10 Hz / 100 ms period; project target solver p95<50 ms. Record all timings,
including failed solves; correctness takes priority. Limit solver BLAS threads
in the separate observer process to avoid planning CPU contention.

## Acceptance criteria
- [x] One common core, ROS separation, audited model/config, signed reverse/body yaw.
- [x] dt=.1/N=20, exactly 21 states/references and 20 controls.
- [x] All tracking/effort/smoothing/terminal costs, injectable fixed weights.
- [x] Velocity/acceleration/steering/rate constraints, warm/reset and failures.
- [x] Deterministic cases, model consistency and horizon tests pass.
- [x] Cold/warm benchmark and timing evidence recorded.
- [x] Read-only ROS node, 10 Hz, diagnostics/path, no actuator publications.
- [x] Freshness/projection/handoff isolation and CPU/overrun evidence.
- [x] Live Main with shadow SUCCESS/PARKED and all protected safety checks pass.
- [x] Existing regressions, compilation, build, diff checks pass or pre-existing
      failures explicitly distinguished; documentation reflects evidence.
Move to completed only after every required live and offline acceptance passes.

## Progress
- CasADi 3.7.2/IPOPT installed and verified in `.venv/nmpc`; no system/Autoware
  packages or files changed. Core and opt-in shadow implementation complete.
- Model parameter audit: CARLA L=2.8605; installed sample vehicle L=2.79 and
  steering=.70. Use CARLA L, Stock angle bounds and conservative 40 deg/s minimum
  Stock MPC rate-table entry. Normal acceleration +/-1, signed speed -1..11.11.
- Initial baseline reproduced: 354 passes, 2 existing template lint failures,
  1 existing copyright skip. Sandbox-only DDS/HUD failures resolved in normal ROS.
- Initial focused tests 49 passed; after measured-rollback fix, 51 passed.
  Additional real IPOPT iteration/timeout tests pass. Final total pending.
- New files pass focused flake8 and pep257. Compilation, shell syntax and package
  build passed. Broad intermediate run: 405 passed, same 2 failures/1 skip.
- First live Main mission `mission_20261108T135858_764769Z`: SUCCESS/PARKED,
  signals/collision/gear/clearance passed. Shadow artifact
  `live/20261108T135841_572266Z`: 575 solves, 63 failures from imposing forward
  sign on tiny measured negative x[0] speed. Kept this trial and its exact sources;
  it is NOT shadow acceptance. No protected implementation changed.
- Corrected only NMPC feasibility: x[0] keeps the actual signed measurement;
  future states retain the selected segment direction. Added forward/reverse
  measured-rollback regressions. No clamping or fake measurements.
- Corrected 800-solve cold/warm benchmark: 0 failures; aggregate (796 samples)
  mean 4.94, median 4.83, p95 7.24, max 12.25 ms. Exact artifact:
  `results/nmpc_shadow/offline/20261108T140322_641665Z`.
- Second live Main `mission_20261108T141556_762586Z`: SUCCESS/PARKED; accepted
  shadow `live/20261108T141056_938506Z`: 576/576 solves successful, engaged
  544/544 at 10.00008 Hz. All-solve mean/median/p95/max 6.29/6.02/9.24/12.28 ms.
- Every requested road phase has successful solves. Main/solver source and phase
  evidence agree. Live graph has only shadow publishers and parameter_events;
  no control publications or service clients. Handoff disables every parking solve.
- Signals 2413 RED stop 1.9069 m/GREEN restart 1.25 s; 2395 GREEN pass, RED 0;
  F/R/F/R with three stopped, measured, confirmed shifts; collision 0; PARKED
  .19694 m/.11340 deg, speed .0000232 m/s, measured swept clearance .54082 m.
- No engaged planning stale or input gaps: max header/receipt age 1.20/.2621 s.
  Engaged callback CPU mean 8.95 ms/100 ms, overrun/missed slots 0/0. Entire node
  lifetime retains seven late intervals/35 missed slots while inactive (WAIT_START
  six, PARKING one), and 87 pre-engage invalid cached geometry rejections.
  Twelve untuned acceleration-proposal jump alarms are preserved; no controls sent.
- Final regression: 407 passed (354 existing + 53 new), the same 2 known template
  lint failures and 1 copyright skip. New 15 Python files pass flake8/pep257;
  all 16 changed/new Python files compile, shell syntax/build/diff checks pass.
- New documentation: docs/kinematic_nmpc_core.md. Timing CSV/YAML, source snapshots,
  graph, source protection audit and all test/build logs retained without replacing
  earlier evidence. The only pre-existing source edit is the setup.py console entry.
- Correlated acceptance: all 17 checks pass in
  `results/nmpc_shadow/live/20261108T141056_938506Z/analysis/20261108T142053_212763Z/validation.yaml`.
  Plan completed after offline/live/regression/documentation acceptance on 2026-11-08.
  Existing CARLA/Stock stack and parked ego retained; owned Shadow stopped normally.
