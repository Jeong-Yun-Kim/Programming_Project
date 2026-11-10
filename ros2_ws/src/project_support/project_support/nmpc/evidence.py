"""Append-only cycle evidence and honest summaries of observed shadow activity."""

from collections import Counter
import csv
from datetime import datetime, timezone
import hashlib
import json
from pathlib import Path

import numpy as np
import yaml


def statistics(values):
    if not values:
        return {'count': 0, 'mean': None, 'median': None, 'p95': None, 'max': None}
    return {
        'count': len(values),
        'mean': float(np.mean(values)),
        'median': float(np.median(values)),
        'p95': float(np.percentile(values, 95)),
        'max': float(np.max(values)),
    }


def new_directory(root):
    directory = Path(root) / datetime.now(timezone.utc).strftime('%Y%m%dT%H%M%S_%fZ')
    directory.mkdir(parents=True, exist_ok=False)
    return directory


def source_hashes(paths):
    return {str(p): hashlib.sha256(Path(p).read_bytes()).hexdigest() for p in paths}


FIELDS = (
    'sim_time',
    'wall_time',
    'monotonic_time',
    'mode',
    'phase',
    'status',
    'backend_status',
    'x',
    'y',
    'yaw',
    'v',
    'reference_x',
    'reference_y',
    'reference_yaw',
    'reference_v',
    'reference_curvature',
    'e_y',
    'e_psi',
    'e_v',
    'nmpc_a',
    'nmpc_delta',
    'a_stock',
    'delta_stock',
    'a_measured',
    'delta_measured',
    'previous_input_source',
    'solve_attempted',
    'success',
    'solve_time_ms',
    'iterations',
    'objective',
    'constraint_violation',
    'trajectory_id',
    'segment_id',
    'warm_start_used',
    'warm_start_reset_reason',
    'state_header_age_s',
    'state_receipt_age_s',
    'reference_header_age_s',
    'reference_receipt_age_s',
    'cycle_time_ms',
    'period_ms',
    'period_overrun',
    'missed_cycles',
    'process_cpu_ms',
    'alarms',
    'detail',
)


class EvidenceWriter:
    """Persist every cycle and summarize only measured solver outcomes."""

    def __init__(self, directory, metadata):
        self.directory, self.metadata = Path(directory), metadata
        self.stream = (self.directory / 'solver.csv').open('x', newline='')
        self.writer = csv.DictWriter(self.stream, fieldnames=FIELDS, extrasaction='ignore')
        self.writer.writeheader()
        self.statuses, self.alarms, self.phases = Counter(), Counter(), Counter()
        self.timings, self.cpu, self.periods = [], [], []
        self.errors = {'e_y': 0.0, 'e_psi': 0.0, 'e_v': 0.0}
        self.max_age = {'reference_header_age_s': 0.0, 'reference_receipt_age_s': 0.0}
        self.solves = self.successes = self.overruns = self.missed = 0
        self.first_solve = self.last_solve = None
        (self.directory / 'metadata.yaml').write_text(yaml.safe_dump(metadata, sort_keys=False))

    def write(self, row):
        output = dict(row, alarms=json.dumps(row.get('alarms', [])))
        self.writer.writerow(output)
        self.stream.flush()
        self.statuses[row['status']] += 1
        self.phases[row['phase']] += 1
        self.alarms.update(row.get('alarms', []))
        self.overruns += int(row.get('period_overrun', False))
        self.missed += row.get('missed_cycles', 0)
        self.cpu.append(row['process_cpu_ms'])
        if row.get('period_ms') is not None:
            self.periods.append(row['period_ms'])
        if row.get('solve_attempted'):
            self.solves += 1
            self.successes += int(row.get('success', False))
            self.timings.append(row['solve_time_ms'])
            self.first_solve = row['sim_time'] if self.first_solve is None else self.first_solve
            self.last_solve = row['sim_time']
            for key in self.errors:
                if row.get(key) is not None:
                    self.errors[key] = max(self.errors[key], abs(row[key]))
        if row['phase'] == 'ROAD_DRIVING':
            for key in self.max_age:
                if row.get(key) is not None:
                    self.max_age[key] = max(self.max_age[key], row[key])

    def close(self):
        self.stream.close()
        summary = {
            'mode': 'shadow',
            'actual_control_publications': 0,
            'live_mission_acceptance': 'NOT_EVALUATED; correlate separate Main mission evidence',
            'solves': self.solves,
            'successes': self.successes,
            'failures': self.solves - self.successes,
            'success_rate': self.successes / self.solves if self.solves else None,
            'first_solve_sim_time': self.first_solve,
            'last_solve_sim_time': self.last_solve,
            'timing_ms': statistics(self.timings),
            'process_cpu_ms': statistics(self.cpu),
            'cycle_period_ms': statistics(self.periods),
            'period_overruns': self.overruns,
            'missed_cycles': self.missed,
            'max_abs_errors': self.errors if self.solves else None,
            'max_road_reference_age_s': self.max_age,
            'statuses': dict(self.statuses),
            'phases': dict(self.phases),
            'alarms': dict(self.alarms),
            'metadata': self.metadata,
        }
        with (self.directory / 'summary.yaml').open('x') as stream:
            yaml.safe_dump(summary, stream, sort_keys=False)
        return summary
