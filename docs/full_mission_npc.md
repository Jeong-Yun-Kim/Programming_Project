# Ground truth NPC validation

The NPC mode reuses candidate_0136, Stock planning/MPC/PID, the signal controller,
parking handoff, barrier restoration and the separate realistic parking config.
Its target remains `[-87.929109, 58.954211, -3.135702]`.

## Run

Start CARLA with Epic quality (the existing Low-quality renderer is unstable on
this map), then build the support package once:

```bash
cd ~/Programming_Project
source /opt/ros/humble/setup.bash
source ~/autoware/install/setup.bash
(cd ros2_ws && colcon build --packages-select project_support --symlink-install)
bash scripts/run_full_mission_npc.sh stack
```

In a second terminal, run each stage only after the preceding stage passes:

```bash
cd ~/Programming_Project
bash scripts/run_full_mission_npc.sh bridge
bash scripts/run_full_mission_npc.sh slow
bash scripts/run_full_mission_npc.sh stop
bash scripts/run_full_mission_npc.sh background
bash scripts/run_full_mission_npc.sh mission --keep-parking-scene
```

The bridge-only stage expects a newly started stack's stopped ego at the road
start. Driving stages let the existing road manager reset a stopped ego, so a
mission can be repeated from PARKED. Retained parking actors are cleaned before
the next driving stage. Do not start a second stack over an existing ego.

Without `--keep-parking-scene`, parking actors are removed on completion. Moving
NPCs and their collision sensors are always removed on completion/error/SIGINT.
For recovery after an uncatchable process kill:

```bash
bash scripts/run_full_mission_npc.sh clean
bash scripts/run_full_mission_parking.sh scene-clean
```

## Scope and timing

- `dummy_planning_inputs.publish_objects` defaults to **true**. Only the NPC
  launch disables that publisher; its grid and pointcloud stay enabled.
- The truth bridge is the sole objects publisher. It rejects publisher conflicts,
  excludes `ego_vehicle`, and includes real vehicles within 100 m. It uses the
  installed PredictedObjects schema, measured bbox centers/dimensions, the existing
  CARLA-to-ROS rotation conversion, object-local twist, relative ROS simulation
  time, CAR classification, probability 1 and UUID5(world ID, actor ID). UUIDs are
  stable for an actor's lifetime; a new actor/world receives a different UUID.
- Constant measured world-velocity paths cover 5 seconds at 0.5-second spacing.
  This is ground truth plus simple prediction, not an onboard perception stack.
- Publication and NPC control run at 10 Hz of simulation time. NPC launch uses
  CARLA's existing `max_real_delta_seconds=0.10`, with the original physics
  `fixed_delta_seconds=0.05`: approximately half real time. This keeps object
  planning output within the existing freshness checks on this machine. Stock
  controller parameters and baseline's default 0.05 wall step are unchanged.
- Initial CARLA connections wait for the first snapshot before the manager reads
  actors. The manager does not tick the world; the existing interface remains the
  only ego command/tick owner.

## Deterministic scene

The lead MKZ is spawned at arc distance 24 m on the saved reference path, then
drives at a target 1.8 m/s after ego engage. It stops only after physical ego
slowdown is verified; it resumes after ego and lead hold a physical stop for at
least 2 simulation seconds and the current trajectory confirms the stop.

The background stage adds two MKZs on CARLA's same-direction adjacent lane,
at arc distances 10 and 32 m. Each drives 16 m on its lane before holding brake.
A third follows a deterministically selected separate road section, at least
12 m from the mission route, for 18 m. No random Traffic Manager choices are used.
Every NPC uses a real actor, vehicle physics and collision sensor.

After ego resumption is proven, the lead accelerates away and is explicitly
removed when it reaches route s=72 m or opens a 22 m bumper gap. This is a staged
interaction fixture: lead removal happens **after** resumption, before the
independent 2413 stop line at approximately s=95 m. The three background cars
remain in their separate lanes until the mission ends.

## Evidence

Each run writes `results/npc/<UTC>/result.yaml`, `telemetry.csv`, and child logs.
The bridge stage checks the actual actor against schema, UUID, frame, timestamp,
velocity, dimensions and publisher count. Driving checks correlate:

1. Actual lead pose/speed and PredictedObjects identity.
2. Upstream path velocity and the obstacle-stop module's trajectory stop.
3. Final trajectory velocity at the ego and actual ego deceleration.
4. Both physical vehicles stopped for at least 2 s, with a fresh planner stop.
5. A shared road location ahead of ego that had zero planned velocity before
   resumption and positive planned velocity afterward, plus actual ego resumption.

Trajectory history behind ego is excluded from the restoration test; cropped
trajectories cannot be extrapolated to a missing stop sample. Following distance
is the projected gap between actual front/rear bounding-box vertices. Collision
sensors cover ego and every moving NPC throughout the run. Background motion
must be observed, not merely spawned.

B-D end after the interaction through the experiment's disengage path. Their
road logger can report interruption because the full road goal was deliberately
not run; the NPC report separately checks disengage and standstill. E requires
the existing road/signal/parking processes to finish and checks their exact new
result files, including signal restoration, barrier restoration and collisions.

Checked-in evidence is under
`configs/generated/validation/candidate_0136_verified/npc/`. The original parking
fixture and its previous validation results remain separate.
