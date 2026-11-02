# Parking speed profile

Scope: preserve Main road/signal/startup/stale/NPC behavior, Hybrid A* geometry,
F/R/F/R, slot/body goal and all stop/gear/completion conditions. No NMPC.
Existing uncommitted Main Mission and signal work belongs to the user.

Inspection: ParkingFollower directly uses .85/.55 cruise and distance taper;
it has no .30 acceleration limiter. The separate reference adapter uses .85/.55
and .30/.30 acceleration/deceleration. Those are not measured actuator limits.

Implementation: shared explicit profile loaded from reverse maneuver config;
legacy defaults retained for callers without the new config. Both reference and
follower use the distance envelope; follower adds a time acceleration ramp after
the unchanged measured gear supervisor. Save profile, source hashes, reference,
duration/segment/overshoot metrics alongside each new run.

Acceptance before completion:
- Offline signed caps 1.50/1.00, .60 acceleration/deceleration, smooth cusp taper
  at least 1.5 m (extend for braking distance), final 1.5 m taper to .35 precision,
  stopped terminal/cusps, unchanged body yaw/geometry/F/R/F/R.
- Existing behavioral regressions and package build pass; report existing lint
  failures/skips without deleting or skipping any tests.
- Two parking-only live SUCCESS runs before Main mission; collision 0, actual
  gear shifts brake-held below .08 with existing .3/.2 holds, position <=.25 m,
  yaw <=1 degree, measured clearance >.50 m, duration clearly below baseline;
  record per-direction target/actual maxima and transient/sustained overshoot.
- Main mission SUCCESS including original signal/handoff checks and PARKED.
- Keep plan active if live acceptance cannot be established.

Acceptance passed on 2026-11-02:
- Original focused baseline 96 passed; 14 new speed tests; full 354 passed.
  Existing flake8/pep257 template failures (2) and copyright skip (1) remain.
  New-file lint, compilation and support package build pass.
- Both parking-only runs SUCCESS, 85.75 s versus 171.15 s (-49.90%), .196171 m /
  .060913 deg, clearance .560221 m, zero collisions. 628 path samples exactly
  match baseline. Three brake-held gear changes and actual confirmation audited.
- Main retry SUCCESS, parking 118.95 s versus 175.05 s (-32.05%), .189080 m /
  .056824 deg, clearance .548852 m, zero collisions, signals/handoff/PARKED pass.
- First Main attempt safely failed existing header freshness during concurrent
  tests; no road fix or weakened check. Both attempts retained.
- Protected installed interface still brakes above 1.2/.8 actual speed; no
  Autoware edits. New targets do not guarantee physical cruise at their caps.
- Source/config/history protection audited, existing user changes preserved.

Evidence: results/parking_speed/20261102T082932_790575Z/ (audits, logs, source
snapshots, plot), results/parking_speed/live/ and Main
results/main_full_mission/mission_20261102T083932_783807Z/.
Documentation: docs/parking_speed_profile.md. Existing historical evidence is
unchanged; stack/server and requested parked scene remain available.
