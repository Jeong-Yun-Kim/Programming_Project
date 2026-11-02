# Parking speed validation evidence

Byte-for-byte copies of local 2026-11-02 results; SHA256/source paths are in
`evidence_index.json`. Historical evidence and original results are unchanged.

Two parking-only drives passed in 85.75 s (49.90% faster). The Main retry passed
with 118.95 s parking (32.05% faster), zero collisions, .189080 m / .056824 deg
final error and .548852 m clearance. The first Main attempt failed the unchanged
road trajectory freshness check and is retained separately.

The Main runs used the existing local Main Mission/startup/stale work, which
was already uncommitted before this speed task. Those implementation changes
are not included in the parking speed commit. Run source/config hashes are
recorded in the original result files. The speed implementation and shared
reverse maneuver configuration are independently usable by the existing
parking runner. See `docs/parking_speed_profile.md` for limits and test results.
