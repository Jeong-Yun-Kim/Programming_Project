# Reverse parking live acceptance — 2026-10-11

Epic CARLA 0.9.16, Town05, Lincoln MKZ 2020. All stages A–E passed.
The separate approved maneuver preserves the original slot center/boundaries,
inward axis and parked actors; its final body yaw is outward +0.3375 degrees.
No NMPC, Stock controller, Autoware interface or HUD changes are included.

Start with [evidence_index.yaml](evidence_index.yaml), which records raw-copy
SHA256 hashes and original local paths, and
[architecture/results](../../../../docs/reverse_parking.md).
Raw CSV CRLF endings and log whitespace are preserved byte-for-byte. Do not
reformat these copies to satisfy source-code whitespace checks.

- `stage_a`: accepted offline swept path; four F/R/F/R segments, three cusps.
- `stage_b`, `stage_c_run1/2/3`: isolated parking success and three further
  identical-start physical repeats. All PATH/DRIVE SUCCESS, collisions 0.
- `stage_d`: Stock road/signal → stopped handoff → reverse parking SUCCESS.
- `stage_e`: NPC bridge/slowdown/stop/resume, three moving background actors,
  signal/road, reverse parking, cleanup and FULL_MISSION SUCCESS. The NPC
  coordinator's report is the overall mission verdict; its parking child
  correctly keeps FULL_MISSION=NOT_RUN because it only owns the parking stage.
- `audit`: independent raw-telemetry gear/stop/distance/hold checks, repeat
  aggregate, plots, geometry diagnosis, ownership/source inventory and tests.
- `source`: exact source/config snapshots used by accepted live drives.
- `failure_*`: immutable failed trials; they are never acceptance evidence.
  Missing static Car/Truck boxes and reverse curb contact were diagnosed and
  corrected before the final inside-lot turnaround strategy was accepted.
- `original_target_regression`: unchanged inward-target fixture succeeded with
  the corrected complete static map. Its search selected F/R/F; historical
  pure-forward evidence remains in the earlier bundle, unchanged.

Accepted `minimum_clearance_m` is the conservative **measured swept** body
clearance to static cars/trucks and both scene MKZs. All walls and slot borders
also retain independent SAT checks with .10 m runtime margin (.30 m planning).
Early failed reports only contain planned clearance and cannot certify the
executed drive. All coordinates are ROS map; yaw is body heading in radians,
errors labelled `_deg` are degrees, gear direction is +1/-1, distances are m,
speeds m/s, and telemetry time is CARLA simulation time.

The three deterministic repeat results have zero observed metric spread,
with distinct sequential CARLA frame ranges; this is not a perturbation study.
The simple follower's reverse speed pulses (maximum around .61 m/s). Research
accuracy of .10 m, comfort and general terrain traversability are not claimed.

`postflight.json` is a failed diagnostic assumption, not a failed live mission:
the script expected a different interface executable name and parking brake=1
after ownership had returned to Stock. `postflight_stock_idle.json` correctly
records one interface, one Epic server, the original ego stopped, and no owned
NPC/fixture actors. Actual parking gear/hold requirements remain unchanged and
are verified by `stage_e_audit.json` before ownership release.

Final regression: 209 passed, no failures/skips, two existing deprecation
warnings. Support-package build passed. The user's pre-existing HUD tests are
included in that local total, while HUD files remain separate user work.
