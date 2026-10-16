# Programming_Project Agent Guide

## Project goal

This repository implements a CARLA + Autoware autonomous-driving project.

Final research target:

- Context-Adaptive NMPC
- unified road driving and precision parking
- comparison against Autoware Stock and Fixed NMPC

Current immediate development target:

- complete reliable forward/reverse Hybrid A* parking
- validate stop → gear shift → reverse tracking → final alignment
- prepare the parking/reference infrastructure that will later be reused by NMPC

Do not implement Context-Adaptive NMPC unless the active task explicitly requests it.

---

## Environment

Primary environment:

- Ubuntu 22.04
- ROS 2 Humble
- CARLA 0.9.16
- Autoware 1.9.0
- Python 3.10
- vehicle: `vehicle.lincoln.mkz_2020`
- map: Town05
- project ROS workspace: `ros2_ws`

Typical shell setup:

```bash
source /opt/ros/humble/setup.bash
source ~/autoware/install/setup.bash
source ros2_ws/install/setup.bash
```

Do not modify `~/autoware`.

---

## Repository map

Important implementation areas:

- `ros2_ws/src/project_support/`
  - ROS2 nodes and launch files
- `ros2_ws/src/project_support/project_support/hybrid_astar_parking.py`
  - parking path generation
- `ros2_ws/src/project_support/project_support/parking_control.py`
  - current parking follower and gear/stop handling
- `scripts/run_parking.py`
  - parking execution and validation
- `scripts/run_full_mission_parking.sh`
  - parking/full-mission runner
- `scripts/run_full_mission_npc.sh`
  - NPC + signal + parking integrated mission
- `configs/generated/validation/candidate_0136_verified/`
  - verified route/parking fixtures
- `tests/`
  - regression tests

Documentation:

- `docs/`
  - source of truth for implementation and validation
- task execution plans:
  - `docs/exec-plans/active/`
  - `docs/exec-plans/completed/`

If these execution-plan directories do not exist, create them when first needed.

---

## Existing verified behavior

The repository already has verified infrastructure for:

- CARLA ↔ Autoware integration
- Town05 route planning
- Stock lateral MPC + longitudinal PID
- traffic-signal response
- ground-truth NPC interaction
- Hybrid A* parking
- road → parking handoff
- experiment logging and analysis

Preserve these behaviors.

The current integrated parking mission may use a forward-only final path.

A separate live test has verified forward → reverse gear transition.

The next parking task is to integrate actual reverse parking into the parking/full-mission flow.

---

## Safety / ownership rules

Never:

- call `world.tick()` from a new visualization/control helper
- change CARLA synchronous/asynchronous ownership without explicit task scope
- destroy the ego vehicle
- publish vehicle control from visualization-only nodes
- overwrite existing validation evidence
- modify historical result files
- weaken collision or freshness checks to make a test pass
- bypass stop-before-shift safety
- fake a successful parking result

CARLA interface remains the simulation/control owner unless the active design explicitly changes that architecture.

Only destroy actors/sensors that the new code explicitly owns.

---

## Parking invariants

Parking must preserve:

1. collision-free Hybrid A* path
2. direction metadata per motion segment
3. explicit cusp / direction-change handling
4. stop before gear change
5. measured actual gear confirmation
6. no following of the next-direction segment before the gear is confirmed
7. final position/yaw/velocity completion checks
8. collision count = 0 for successful runs

Forward and reverse velocities must use explicit signed direction semantics internally.

Vehicle yaw always means the physical body heading.

Do not reverse yaw by 180 degrees merely because the vehicle is reversing.

---

## Development method

For non-trivial tasks:

1. inspect existing implementation
2. reproduce current behavior or failure
3. write/update an execution plan under `docs/exec-plans/active/`
4. define acceptance criteria before major edits
5. make the smallest coherent implementation change
6. run focused tests
7. run regression tests
8. perform live CARLA validation when available
9. store new evidence without overwriting previous evidence
10. update documentation
11. move the execution plan to `docs/exec-plans/completed/` only after acceptance criteria pass

Do not report a feature as complete based only on unit tests when the task requires CARLA behavior.

---

## Testing

Prefer targeted tests first, then repository regression tests.

At minimum for Python changes:

```bash
python3 -m py_compile <changed_python_files>
```

For shell changes:

```bash
bash -n <changed_shell_files>
```

For ROS2 package changes:

```bash
cd ros2_ws
colcon build --packages-select project_support --symlink-install
```

Do not hide pre-existing lint/test failures.

Clearly separate:

- newly introduced failures
- existing known failures
- skipped tests

---

## Evidence rules

Every live validation must create a new timestamped result directory.

Never overwrite prior successful evidence.

Record when relevant:

- path segments
- direction/cusp information
- gear state
- gear changes
- speed
- position error
- yaw error
- collision count
- minimum clearance
- completion state
- source/config identifiers

---

## Code-change rules

Prefer reuse over duplicate implementations.

Before adding a new:

- gear supervisor
- path projection utility
- coordinate conversion
- parking-completion check
- collision check

search the repository for an existing implementation.

Do not perform unrelated refactors during a feature task.

Do not change public behavior of existing Stock experiments unless explicitly required.

---

## Git rules

Never discard existing user changes.

Do not use destructive reset/checkout commands against unknown local work.

Before editing:

```bash
git status --short
git branch --show-current
```

If the worktree already contains changes, preserve them and distinguish them from changes made for the active task.

Do not rewrite existing commits.

---

## Definition of done

A task is complete only when:

- requested behavior is implemented
- focused tests pass
- relevant regressions pass
- live validation passes when required
- safety invariants remain intact
- documentation reflects actual behavior
- known limitations are explicitly reported

Do not claim unsupported results.
