#!/usr/bin/env python3
"""Read immutable active evidence and write a new timestamped analysis directory."""
import argparse
from collections import Counter
import csv
from datetime import datetime, timezone
import json
import math
from pathlib import Path

import numpy as np
import yaml


def metrics(rows, value, stamp='sim_time'):
    samples = []
    for row in rows:
        if not row.get(value) or not row.get(stamp):
            continue
        t, v = float(row[stamp]), float(row[value])
        if math.isfinite(t) and math.isfinite(v) and (not samples or t > samples[-1][0]):
            samples.append((t, v))
    if not samples:
        return None
    t, v = np.array(samples).T
    derivative = np.diff(v) / np.diff(t)
    return dict(samples=len(v), rms=float(np.sqrt(np.mean(v*v))),
                max_abs=float(np.max(np.abs(v))),
                derivative_rms=float(np.sqrt(np.mean(derivative**2))) if len(derivative) else None,
                derivative_max_abs=float(np.max(np.abs(derivative))) if len(derivative) else None)


def analyze(directory):
    rows = list(csv.DictReader((directory / 'control.csv').open()))
    driving = [r for r in rows if r['published'] == 'True']
    # Existing gate emergency messages use wall stamps, while forwarded NMPC
    # messages use simulation stamps. Differentiate observed commands on their
    # monotonic receipt times, never across those two header clock domains.
    for row in driving:
        if row.get('applied_receipt_age_s'):
            row['applied_receipt_time'] = (float(row['monotonic_time'])
                                           - float(row['applied_receipt_age_s']))
    parking = [r for r in rows if r['parking_phase'] in ('WAIT_STOP', 'PARKING', 'PARKED')]
    summary = yaml.safe_load((directory / 'summary.yaml').read_text())
    ownership = yaml.safe_load((directory / 'controller_ownership.yaml').read_text())
    def valid(row, key):
        return row.get(key) not in (None, '')
    counts = {}
    for key in ('router_stock_forwarded', 'router_nmpc_forwarded'):
        values = [int(r[key]) for r in parking if valid(r, key)]
        # DDS status sampled in the same serialized executor can lag one frame
        # at transition. Also report the settled parking interval separately.
        stable = [int(r[key]) for r in parking[3:] if valid(r, key)]
        counts[key] = dict(first=values[0] if values else None,
                           last=values[-1] if values else None,
                           settled_change=max(stable)-min(stable) if stable else None)
    return dict(source=str(directory.resolve()), summary=summary,
                alarm_counts=dict(Counter(alarm for row in rows
                                          for alarm in json.loads(row['alarms']))),
                acceleration_jump_events=[{key: row[key] for key in
                    ('sim_time', 'v', 'reference_v', 'applied_a', 'nmpc_a', 'command_jerk')}
                    for row in rows if 'LARGE_ACCELERATION_JUMP' in row['alarms']],
                moving_max_command_jerk=max((abs(float(row['command_jerk'])) for row in driving
                                            if abs(float(row['v'])) > .15), default=None),
                applied_acceleration=metrics(driving, 'applied_a', 'applied_receipt_time'),
                applied_steering=metrics(driving, 'applied_delta', 'applied_receipt_time'),
                measured_acceleration=metrics(driving, 'a_measured'),
                measured_steering=metrics(driving, 'delta_measured'),
                sampled_statuses=dict(Counter(r['status'] for r in rows)),
                driving_publications=len(driving),
                parking_road_publications=sum(r['published'] == 'True' for r in parking),
                parking_router_counters=counts,
                ownership_conflicts=ownership['conflict_count'],
                ownership_restored=ownership['restored'],
                max_footprint_offset=max((float(r['max_corner_offset']) for r in driving
                                          if valid(r, 'max_corner_offset')), default=None),
                events=[e for e in ownership['events'] if e['action'] in
                        ('TAKEOVER', 'RELEASED', 'PARKING_PHASE', 'ABORT')])


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('directory', type=Path)
    args = parser.parse_args()
    report = analyze(args.directory)
    root = Path(__file__).resolve().parents[1]
    output = root / 'results/nmpc_active' / ('analysis_' + datetime.now(timezone.utc).strftime('%Y%m%dT%H%M%S_%fZ'))
    output.mkdir()
    (output / 'analysis.yaml').write_text(yaml.safe_dump(report, sort_keys=False))
    print(output)


if __name__ == '__main__':
    main()
