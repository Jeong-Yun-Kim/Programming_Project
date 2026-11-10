# Common NMPC Road + Parking acceptance — 2026-11-11 KST

This is a compact, immutable copy of the accepted strict-handoff audit and its
threshold-only failed trials. The original `results/` tree remains local under
the repository's existing ignore policy. Original evidence was not moved or
removed. `manifest.json` records the source paths and SHA-256 values of copies.

- Final full mission: Road NMPC + Parking NMPC, SUCCESS / PARKED.
- Strict release: measured 0.0 m/s, continuous stop 1.10 s; command overlap 0.
- Solver: 1690/1690 success, p95 9.197 ms, maximum 14.884 ms.
- Regression: 578 passed, 2 pre-existing global lint failures, 1 copyright skip.
- Two threshold-only runs failed safely; both are explicitly preserved separately.

Read [summary.md](summary.md), [acceptance.yaml](acceptance.yaml), and
[threshold_only_failures.yaml](threshold_only_failures.yaml).
[Implementation and limitations](../../../../docs/nmpc_parking_control.md) and
[completed execution plan](../../../../docs/exec-plans/completed/nmpc_parking_control.md)
contain the complete development history. Paths inside copied evidence refer to
the original local workspace. This export is a review archive, not a substitute
for fresh predecessor-stage validation when launching a new live experiment.

`production.patch` is relative to the dirty worktree at the start of the strict
handoff task. It documents that task's scope; the repository commit also includes
previously uncommitted Common NMPC/Main Mission implementation dependencies.
