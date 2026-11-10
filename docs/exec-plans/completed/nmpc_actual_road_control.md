# Common NMPC actual road control

## Goal
Connect the existing Common Kinematic NMPC to the formal road command path.
Road owner NMPC; parking owner unchanged ParkingFollower. Reuse the solver,
reference, projection, weights, constraints and diagnostics. No alpha/beta,
Fixed comparison mode, perception work or parking controller changes.

## Stable protected baseline
Read root AGENTS.md and current git status. Preserve all existing user changes.
Epic CARLA/Town05 Main mission: 11.11 m/s ceiling, physics/wall dt .05 s,
2413 RED stop/GREEN restart, 2395 GREEN pass, F/R/F/R PARKED, collision/RED 0.
Parking config currently F/R 1.50/1.00 m/s and acceleration/deceleration .60;
all speed/parking regressions remain protected. Common NMPC shadow: 576/576,
p95 9.24 ms, no vehicle publication, 407 regression passes, known template lint
failures/skip. Baseline hashes/status captured in a fresh results/nmpc_active audit.
Never modify ~/autoware or historic evidence, tick the world, or destroy ego.

## Current Shadow architecture
Existing nmpc/{config,data,model,solver,weights,reference,shadow,evidence} core,
nmpc_shadow_node, isolated CasADi 3.7.2/IPOPT venv. dt=.1/N=20; 21 body state
references, 20 controls, signed velocity. RoadReferenceTracker reuses
ProjectionContext. Existing shadow remains read-only and unchanged.

## Existing vehicle control path investigation
Inspect installed/source trajectory follower, vehicle command gate, CARLA ROS
adapter and final VehicleControl writer. Capture live endpoint identities, types,
QoS, component IDs, engagement and parking ownership before any publication.
No topic selection based on assumptions. Parking command topic is excluded.
Investigate how the gate handles missing commands/emergency and stopped ownership
transfer, including manager cleanup and steering-neutral initialization.

## Controller ownership design
Explicit stock, nmpc_shadow, nmpc_active modes. Stock source remains available.
Use project-owned static launch remapping of Stock's output, with
readback and exactly one independent router at the gate's AUTO-control input.
The router selects Stock or NMPC through a stopped/disengaged service handshake.
It independently enforces the command lease and renews the gate heartbeat.
No simultaneous Stock/NMPC vehicle commands; no automatic Stock fallback.
No new route/engage owner: existing manager retains route/logger/engage lifecycle.

## Road control adapter
Separate adapter and active node from the immutable common solver and shadow node.
Only audited formal road control input may receive NMPC driving commands.
Input must be fresh, reference valid, solve successful/finite and within bounds.
Every actual publication records source result, applied fields and authority.

## Command mapping
Audit front-tire angle/sign and acceleration/velocity/jerk validity semantics.
Use next reference speed for the audited Autoware start-intent field and first
solver control for acceleration/tire angle. Record gate transformation/actual final topic feedback.
Use previous command actually forwarded to the vehicle path for smoothness.
No silent clipping or fabricated fields. Analyze all 12 shadow acceleration jumps
before first active test; preserve weights unless evidence requires a scoped fix.

## Command rate
10 Hz solves and driving commands, dt=.1/N=20 unchanged. Any gate hold behavior
and timeout must be audited and documented; no unbounded stale command hold.

## Safety gates
State/reference/solution ages, finite values, constraints, projection identity,
single owner, allowed road phase, corridor, yaw, reverse, collision and RED checks.
Derive numeric limits from route/lane width and baseline evidence before stage C.
Preserve Main receipt/header freshness semantics and optimized planner modules.

## Takeover / release sequence
Stopped + disengaged -> audit graph -> isolate Stock -> verify selected input has
one NMPC owner -> manager engages -> staged active road -> stable stop -> manager
disengages -> NMPC publication ceases/releases -> existing parking acquires.
Never send road commands in parking. Record takeover/release/parking timestamps.

## Failure fallback policy
Prefer stop-and-fail, no automatic Stock transition. Audit independent gate
emergency/timeout mechanisms so node failure cannot retain last throttle.
Stop immediately issuing driving commands on invalid data; request existing safe
stop path, keep safe supervision until measured stop, then disengage/fail run.
Do not continue stages after failed acceptance.

## Staged live validation
A dry command mapping (actual publications zero); B stationary safety;
C Main initial straight -> safe stop/release;
D same route through first curve; E road to before 2413;
F 2413 RED stop; G GREEN restart; H 2395 pass; I approach stop;
J handoff; K unchanged F/R/F/R parking; L PARKED.
Choose stop points from actual route geometry; use debug scenarios only after a
Main-stage failure. Every attempt gets a new timestamped evidence directory.

## Full Mission validation
Final uninterrupted run uses NMPC from START through approach, then existing
parking. Reuse Main signal/collision/freshness/gear/completion acceptance.
Record control.csv, solver.csv, summary.yaml, controller_ownership.yaml, endpoint
snapshots and exact config/source IDs. Include tracking/comfort/timing metrics,
planning ages, CPU/cadence, alerts and failed attempts without overwriting.

## Acceptance criteria
- [x] Exact command chain, field/sign conventions and live endpoints audited.
- [x] Explicit stock/shadow/active modes, one owner and independent stale-command stop.
- [x] Common solver reused, fixed initial weights, no new optimizer or parking edits.
- [x] Mapping/freshness/failure/ownership offline tests and protected regressions pass.
- [x] A/B validated before C; C straight passes before D curve and E road.
- [x] RED stop, GREEN restart, 2395 and approach stop pass in sequence.
- [x] Final Main SUCCESS/PARKED with NMPC road, existing F/R/F/R parking.
- [x] Collision/RED/owner conflicts/NaN/Inf/planning stale zero, gear safety PASS.
- [x] Solver success and p95<50 ms; no active 100 ms command-period overrun.
- [x] Evidence, compile/build/diff checks and documentation complete.
Do not move to completed before actual Main mission road-control success and
all required acceptance passes. Report pre-existing lint failures separately.

## Progress
- Initial status/source audit captured; existing code and formal command path
  investigation in progress. No actual NMPC command has been published.
- Added separate road adapter, active node, reversible ownership/evidence and
  staged Main runner. Core/model/weights/reference and parking code unchanged.
- Adapter + core + Main/HUD focus: 150 passed. Repository tests/: 416 passed;
  full package-test-inclusive regression still pending. Build/diff checks pass.
- Corrected dry A accepted: A/20261108T160228_294636Z, no command publication.
- B/20261108T160306_609054Z failed before acquisition: installed MT control
  executor crashed on component unload (invalid guard condition). Gate retained
  independent braking; no road test attempted. Historical failed evidence kept.
  Recovery restores only Stock/selector/shift components from original settings;
  CARLA/ego/gate/planning remain running. Future active stacks explicitly select
  single-thread control executor using --controller-mode nmpc_active at stack
  startup. Stock default remains MT. Active preflight rejects MT hot-unload.
- Stationary alignment is an explicit disengaged setup operation, separate from
  driving solutions. It removes retained parking/Stock steer at the final gate;
  unmeasured optional derivative fields are marked undefined.
- Second B (B/20261108T160926_901429Z) disproved the single-thread workaround:
  the same invalid guard-condition failure occurred after unloading Stock.
  **No component hot unload remains in the implementation.** Executor changes
  have also been removed. Final design uses two static launch remaps (Stock
  control and external-selector heartbeat), an independent road router, and
  stopped selection handshake. Original MT executor/Stock/shift/selector code
  and parameters remain. NMPC stack is explicit opt-in; default Stock unchanged.
  Focused new router/adapter + core + Main regression: 118 passed. Build passes.

- Final architecture Stage B PASS: `results/nmpc_active/B/20261108T161550_558029Z`. Router SIGSTOP caused independent gate -2.4 m/s² brake; measured displacement 0 m, 12 stationary alignment messages, zero driving publications, stopped Stock restoration successful. Stage C initial 20 m is now authorized by staged evidence.

- C/20261108T161924_508697Z PASS: 69/69 solves, p95 8.915 ms, max CTE .005434 m, max yaw .002206 rad, max active speed 6.878 m/s, collision 0, stop triggered at 20 m and completed near 32.08 m (before first curve ~48 m), Stock restoration PASS. Prior C stalled safely due Autoware motion start-intent semantics; adapter now uses next reference velocity, without changing a/delta/weights/core.

- D/20261108T162058_229363Z PASS: 191/191, p95 8.019 ms, CTE max .2741 m, yaw max .09390 rad, collision 0, controlled stop before RED line. E/20261108T162245_984557Z PASS: 210/210, p95 9.246 ms, execution overruns/missed cycles 0, footprint max 1.285 m inside 1.70 m corridor, final front clearance to RED line 2.161 m. Full uninterrupted validation now in progress.

- First uninterrupted FULL/20261108T162511_768400Z FAILED after 2413 RED stop
  and GREEN restart: high-speed steering oscillation, footprint abort, collision 1
  during braking. Evidence is retained; Full Mission acceptance remains open.
- Audited .2 s CARLA steering lag and gate filtering. Added active-only existing
  converter steer-map/P calibration with exact stopped process restoration;
  core/model/weights unchanged. Added early fast-straight yaw and actuation
  saturation aborts. Calibration A/B rerun PASS (163417/163510); all road stages
  must repeat. Current focused adapter/core tests: 94 passed.

- Calibrated C/D/E passed (163726 / 163819 / 163922). FULL/164055 failed safely
  at Parking Approach, collision 0, after verified RED stop/GREEN restart/2395.
  Main-thread CARLA verification RPC delayed ROS clock/input servicing: a repeated
  sim timestamp and 159 ms timer gap caused router command-age rejection. Limits
  were not relaxed. ROS now runs in a dedicated SingleThreadedExecutor thread;
  CARLA supervision remains separate, and no solver calls overlap. B/164344
  passed after this correction. Full acceptance is still pending.

- FULL/165035 again completed road and stable signal checks, but the additional
  observer incorrectly treated signal restoration behind ego as a new RED
  crossing at Parking Approach. It safely stopped, collision 0; no acceptance
  claimed. The observer now latches each verified GREEN crossing (2413/2395),
  retains rejection of non-GREEN first crossings, and leaves the existing Main
  signal validator unchanged. Four new regressions cover this lifecycle; the
  active-adapter + existing signal suite passes 76 tests. Final rerun pending.


## Final acceptance — 2026-11-08 UTC

All requested road integration acceptance criteria passed in one uninterrupted
run: `results/nmpc_active/FULL/20261108T165336_025338Z` and
`results/main_full_mission/mission_20261108T165344_576632Z/result.yaml`.
Main SUCCESS, PARKED, NMPC road, unchanged ParkingFollower F/R/F/R, gear safety
PASS, collision/RED/ownership conflicts/planning stale/NaN/Inf zero. 551/551
successful solves; p95 8.963 ms, max 12.250 ms; execution overrun/missed cycles 0.
Actual period mean 100.000 ms / max 107.202 ms is reported separately from
execution duration. Parking NMPC publication 0, router forwarding count unchanged.
Original converter parameters and stopped Stock selection restored successfully.

2413 RED stopped .963 m before line, stable 2 s; GREEN restart .400 s; 2395 GREEN
pass. Handoff speed 2.10e-7 m/s, stable stop 3.75 s. Parking position .1975 m,
yaw .4274 degrees, measured clearance .5388 m. The parking yaw differs from the
old ~.1-degree result; existing acceptance passes and no parking tuning occurred.

Final regression: 458 passed, existing global flake8/pep257 failures 2, existing
copyright skip 1, warnings 2. No tests removed or newly skipped. Compile, shell
syntax, targeted Ruff, project_support colcon build and git diff --check pass.
Bare-root pytest's historical-evidence duplicate-module collection failure is
also preserved; actual test roots were both run completely. A leaked environment
variable in an existing test was fixed through restoration, without planner edits.

See `results/nmpc_active/analysis_20261108T170044_422671Z/acceptance.yaml` for
machine-checked acceptance and `analysis.yaml` for derived metrics. A prior
analysis used mixed-domain applied stamps; its applied metrics are superseded,
not overwritten. Full raw evidence and all failed attempts remain intact.

Known limits: fixed untuned weights; approximate MKZ actuator lag calibration;
one final accepted run; five stationary brake-transition acceleration alarms;
gate retains steering during emergency braking, so arbitrary high-speed fault
recovery is not claimed. Recovered control launch and restored standalone
converter are separate processes whose PIDs are recorded and must be stopped
with the original stack later. No Autoware file, ego ownership, reference/core,
parking, signal, speed profile or gear implementation was changed.

Next step: parking NMPC shadow and staged takeover using the existing gear/stop
supervisor before adaptive scheduling; neither is implemented in this task.
