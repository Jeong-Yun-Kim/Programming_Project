#!/usr/bin/env python3
"""Headless, failure-inclusive CSV evaluation for all controller/scenario pairs."""
import argparse
import csv
import json
import math
import os
from pathlib import Path
import sys
import tempfile

import numpy as np

# Set before importing pyplot; never require a display or writable home cache.
os.environ.setdefault('MPLCONFIGDIR', str(Path(tempfile.gettempdir()) / 'project_experiment_matplotlib'))
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / 'ros2_ws/src/project_support'))
from project_support.scenarios import safe_name

FILTER = dict(sample_period_s=0.05, median_samples=5, mean_samples=11,
              max_interpolation_gap_s=0.5, boundary='edge padding', derivative='numpy.gradient, central differences')
NAN = float('nan')


def numeric(value):
    try:
        return float(value)
    except (ValueError, TypeError):
        return NAN


def resample(t, values, grid):
    """No extrapolation or bridging data gaps longer than 0.5 seconds."""
    mask = np.isfinite(t) & np.isfinite(values)
    t, values = t[mask], values[mask]
    result = np.full(len(grid), np.nan)
    if len(t) < 2:
        return result
    for indices in np.split(np.arange(len(t)), np.where(np.diff(t) > FILTER['max_interpolation_gap_s'])[0]+1):
        if len(indices) < 2:
            continue
        a, b = indices[0], indices[-1]
        inside = (grid >= t[a]) & (grid <= t[b])
        result[inside] = np.interp(grid[inside], t[indices], values[indices])
    return result


def filter_acceleration(values):
    """Centered median removes isolated spikes; centered mean smooths jerk input."""
    result = np.full(len(values), np.nan)
    indices = np.flatnonzero(np.isfinite(values))
    for segment in np.split(indices, np.where(np.diff(indices) != 1)[0]+1):
        if len(segment) < FILTER['mean_samples']:
            continue
        x = values[segment]
        width = FILTER['median_samples']
        windows = np.lib.stride_tricks.sliding_window_view(np.pad(x, width//2, mode='edge'), width)
        x = np.median(windows, axis=1)
        width = FILTER['mean_samples']
        x = np.convolve(np.pad(x, width//2, mode='edge'), np.ones(width)/width, mode='valid')
        result[segment] = x
    return result


def derivative(values, dt):
    result = np.full(len(values), np.nan)
    indices = np.flatnonzero(np.isfinite(values))
    for segment in np.split(indices, np.where(np.diff(indices) != 1)[0]+1):
        if len(segment) >= 3:
            result[segment] = np.gradient(values[segment], dt)
    return result


def rms(values):
    values = values[np.isfinite(values)]
    return float(np.sqrt(np.mean(values**2))) if len(values) else NAN


def absmax(values):
    values = values[np.isfinite(values)]
    return float(np.max(np.abs(values))) if len(values) else NAN


def finite_mean(values):
    values = np.asarray(values, dtype=float)
    values = values[np.isfinite(values)]
    return float(np.mean(values)) if len(values) else NAN


def load_run(path, acceleration_source='localization'):
    warnings = []
    with path.open() as stream:
        rows = list(csv.DictReader(stream))
    meta_path = path.with_suffix('.json')
    try:
        meta = json.loads(meta_path.read_text()) if meta_path.exists() else {}
    except (ValueError, OSError) as exc:
        meta = {}
        warnings.append(f'Invalid metadata: {exc}')
    names = list(rows[0]) if rows else []
    raw = {key: np.array([numeric(row.get(key)) for row in rows]) for key in names}
    time_values = raw.get('elapsed_s', np.array([]))
    # Preserve acquisition order: time reversal is a clock/reset error, not a
    # reason to sort samples and silently mix different trajectories.
    keep = []
    previous = -math.inf
    for i, value in enumerate(time_values):
        if math.isfinite(value) and value > previous:
            keep.append(i)
            previous = value
    discarded = len(rows)-len(keep)
    if discarded:
        warnings.append(f'{discarded} duplicate/nonmonotonic/nonfinite timestamps discarded')
    data = {key: values[keep] for key, values in raw.items()}
    t = data.get('elapsed_s', np.array([]))
    get = lambda key: data.get(key, np.full(len(t), np.nan))
    dt = FILTER['sample_period_s']
    grid = np.arange(t[0], t[-1]+dt*0.1, dt) if len(t) >= 2 else np.array([])
    sampled = {key: resample(t, get(key), grid) for key in data}
    sample = lambda key: sampled.get(key, np.full(len(grid), np.nan))
    raw_key = 'carla_acceleration_longitudinal_raw_mps2'
    raw_coverage = np.mean(np.isfinite(get(raw_key))) if len(t) else 0.0
    # A batch always uses the same explicitly chosen source. Never silently
    # mix raw CARLA physics and the bridge's twist2accel-filtered measurement.
    source = raw_key if acceleration_source == 'carla' else 'acceleration_x_mps2'
    if raw_coverage < 0.9:
        warnings.append('CARLA raw acceleration <90% coverage')
    accel = filter_acceleration(sample(source))
    jerk = derivative(accel, dt)
    steer_rate = derivative(sample('steering_tire_angle_rad'), dt)
    sampled.update(acceleration_filtered_mps2=accel, jerk_filtered_mps3=jerk,
                   steering_rate_measured_radps=steer_rate,
                   carla_acceleration_filtered_mps2=filter_acceleration(sample(raw_key)))
    sampled['carla_jerk_filtered_mps3'] = derivative(sampled['carla_acceleration_filtered_mps2'], dt)
    outcome = meta.get('status', 'unknown')
    reason = meta.get('reason', 'no_metadata_success_not_assumed')
    if outcome in ('preparing', 'running'):
        outcome, reason = 'failed', f'incomplete_run:{outcome}'
    if not len(t):
        outcome, reason = 'failed', meta.get('reason', 'no_samples')
    duration = float(t[-1]-t[0]) if len(t) else NAN
    if meta.get('completion_time_s') is not None:
        duration = float(meta['completion_time_s'])
    distance = NAN
    if len(t) >= 2:
        steps = np.hypot(np.diff(get('x_m')), np.diff(get('y_m')))
        valid = np.isfinite(steps) & (np.diff(t) <= FILTER['max_interpolation_gap_s'])
        distance = float(np.sum(steps[valid]))
        if not np.all(valid):
            warnings.append('Distance is a lower bound: gaps/invalid XY omitted')
    metrics = dict(run=path.stem, status=outcome, success=int(outcome == 'success'), reason=reason,
                   rows=len(t), discarded_timestamps=discarded,
                   completion_time_s=duration if outcome == 'success' else NAN,
                   run_duration_s=duration, actual_distance_m=distance,
                   max_velocity_mps=absmax(get('longitudinal_velocity_mps')),
                   mean_velocity_mps=finite_mean(sample('longitudinal_velocity_mps')),
                   velocity_rmse_mps=rms(sample('velocity_error_mps')),
                   cte_rmse_m=rms(sample('cross_track_error_m')),
                   cte_max_m=absmax(get('cross_track_error_m')),
                   yaw_rmse_rad=rms(sample('yaw_error_rad')),
                   yaw_max_rad=absmax(get('yaw_error_rad')),
                   acceleration_rms_mps2=rms(accel), acceleration_max_mps2=absmax(accel),
                   jerk_rms_mps3=rms(jerk), jerk_max_mps3=absmax(jerk),
                   acceleration_raw_rms_mps2=rms(get(source)), acceleration_raw_max_mps2=absmax(get(source)),
                   carla_raw_acceleration_max_mps2=absmax(get(raw_key)),
                   steering_angle_rms_rad=rms(sample('steering_tire_angle_rad')),
                   steering_angle_max_rad=absmax(get('steering_tire_angle_rad')),
                   steering_rate_rms_radps=rms(steer_rate), steering_rate_max_radps=absmax(steer_rate),
                   final_goal_position_error_m=float(get('goal_distance_m')[-1]) if len(t) else NAN,
                   final_goal_yaw_error_rad=abs(float(get('goal_yaw_error_rad')[-1])) if len(t) else NAN,
                   acceleration_source=source, raw_acceleration_coverage=float(raw_coverage),
                   filtered_acceleration_coverage=float(np.mean(np.isfinite(accel))) if len(accel) else 0.0,
                   warnings='; '.join(warnings))
    return dict(path=path, metadata=meta, metrics=metrics, t=t, data=data, grid=grid, sampled=sampled)


def write_summary(runs, output):
    keys = list(runs[0]['metrics'])
    metrics = [run['metrics'] for run in runs]
    numerical = [key for key in keys if isinstance(metrics[0][key], (int, float))]
    aggregates = []
    for kind in ('mean', 'std', 'valid_count', 'missing_count'):
        row = dict(run=f'ALL_RUNS_{kind}', status='includes_failed_and_unknown')
        for key in numerical:
            values = np.array([m[key] for m in metrics], dtype=float)
            values = values[np.isfinite(values)]
            row[key] = (len(values) if kind == 'valid_count' else len(metrics)-len(values) if kind == 'missing_count'
                        else float(np.mean(values)) if kind == 'mean' and len(values)
                        else float(np.std(values, ddof=1)) if kind == 'std' and len(values) > 1 else NAN)
        aggregates.append(row)
    with (output/'summary.csv').open('w', newline='') as stream:
        writer = csv.DictWriter(stream, fieldnames=keys)
        writer.writeheader()
        writer.writerows(metrics+aggregates)
    text = [f'Runs: {len(runs)}; success: {sum(m["success"] for m in metrics)}; '
            f'failed/unknown: {sum(not m["success"] for m in metrics)}',
            'All run rows are included. NaN is unavailable, never zero. valid_count/missing_count are explicit.',
            'Completion time is defined only for success; run_duration includes timeouts/failures.',
            'Signal averages include failed runs with available samples. Std uses ddof=1.',
            f'Acceleration filter: {json.dumps(FILTER)}',
            'RMS/means use a uniform 20 Hz grid; maxima of tracking/steering/velocity use original samples.',
            'Raw acceleration and filtered acceleration/jerk are exported separately; no source CSV is modified.', '']
    for m in metrics:
        text.append(f'{m["run"]}: {m["status"]}, {m["reason"]}; {m["warnings"]}')
    text.append('')
    for key in numerical:
        text.append(f'{key}: mean={aggregates[0][key]:.6g}, std={aggregates[1][key]:.6g}, '
                    f'valid={aggregates[2][key]}/{len(runs)}, missing={aggregates[3][key]}')
    (output/'summary.txt').write_text('\n'.join(text)+'\n')
    (output/'filter_config.json').write_text(json.dumps(FILTER, indent=2)+'\n')
    for run in runs:
        keys = ['acceleration_filtered_mps2', 'jerk_filtered_mps3', 'steering_rate_measured_radps',
                'carla_acceleration_filtered_mps2', 'carla_jerk_filtered_mps3']
        with (output/f'{run["path"].stem}_filtered.csv').open('w', newline='') as stream:
            writer = csv.writer(stream)
            writer.writerow(['elapsed_s']+keys)
            writer.writerows(zip(run['grid'], *(run['sampled'][key] for key in keys)))


def save_figure(fig, path):
    for ax in fig.axes:
        ax.grid(True, alpha=0.25)
        handles, labels = ax.get_legend_handles_labels()
        if handles:
            ax.legend(fontsize=7, loc='best')
    fig.tight_layout()
    fig.savefig(path, dpi=150, bbox_inches='tight')
    plt.close(fig)


def plot_runs(runs, output):
    fig, ax = plt.subplots(figsize=(9, 7))
    for run in runs:
        data = run['data']
        label = f'{run["path"].stem} ({run["metrics"]["status"]})'
        if 'x_m' in data:
            ax.plot(data['reference_x_m'], data['reference_y_m'], '--', alpha=0.6, label=f'{label} reference')
            ax.plot(data['x_m'], data['y_m'], label=f'{label} actual')
        reference = run['metadata'].get('scenario_definition') or {}
        if reference.get('reference_path') and run is runs[0]:
            ax.plot([p['x'] for p in reference['reference_path']], [p['y'] for p in reference['reference_path']],
                    ':', color='black', label='CARLA lane reference (discovery)')
    ax.set(xlabel='Map X [m]', ylabel='Map Y [m]', title='Trajectory: planner reference and actual XY', aspect='equal')
    save_figure(fig, output/'trajectory.png')
    figures = {
        'velocity_tracking.png': [('Velocity [m/s]', [('reference_velocity_mps', 'reference'), ('longitudinal_velocity_mps', 'actual'), ('command_velocity_mps', 'final command')])],
        'tracking_errors.png': [('CTE [m]', [('cross_track_error_m', 'CTE')]), ('Yaw error [rad]', [('yaw_error_rad', 'yaw')])],
        'acceleration_jerk.png': [('Acceleration [m/s²]', [('acceleration_x_mps2', 'localization'), ('carla_acceleration_longitudinal_raw_mps2', 'CARLA raw'), ('acceleration_filtered_mps2', 'filtered')]), ('Jerk [m/s³]', [('jerk_filtered_mps3', 'filtered measured'), ('command_jerk_mps3', 'final command')])],
        'steering.png': [('Tire angle [rad]', [('steering_tire_angle_rad', 'measured'), ('command_steering_tire_angle_rad', 'command')]), ('Steering rate [rad/s]', [('steering_rate_measured_radps', 'measured derivative'), ('command_steering_rate_radps', 'command')])],
        'goal_convergence.png': [('Goal distance [m]', [('goal_distance_m', 'distance')]), ('Goal yaw error [rad]', [('goal_yaw_error_rad', 'yaw error')])],
    }
    for filename, panels in figures.items():
        fig, axes = plt.subplots(len(panels), 1, figsize=(11, 3.5*len(panels)), squeeze=False)
        for ax, (ylabel, series) in zip(axes[:, 0], panels):
            for run in runs:
                for key, label in series:
                    derived = key in ('acceleration_filtered_mps2', 'jerk_filtered_mps3', 'steering_rate_measured_radps')
                    data = run['sampled'] if derived else run['data']
                    t = run['grid'] if derived else run['t']
                    if key in data:
                        ax.plot(t, data[key], alpha=0.7, linewidth=0.9,
                                label=f'{run["path"].stem} {label} [{run["metrics"]["status"]}]')
            ax.set(xlabel='Time since engage [s]', ylabel=ylabel)
        save_figure(fig, output/filename)
    fig, axes = plt.subplots(2, 3, figsize=(15, 8))
    for ax, metric in zip(axes.flat, ['run_duration_s', 'cte_rmse_m', 'velocity_rmse_mps',
                                     'jerk_rms_mps3', 'steering_rate_rms_radps', 'final_goal_position_error_m']):
        values = np.array([run['metrics'][metric] for run in runs])
        colors = ['tab:blue' if run['metrics']['success'] else 'tab:red' for run in runs]
        ax.bar(np.arange(len(runs)), values, color=colors, alpha=0.7)
        mean = finite_mean(values)
        finite = values[np.isfinite(values)]
        std = float(np.std(finite, ddof=1)) if len(finite) > 1 else 0.0
        if np.isfinite(mean):
            ax.axhline(mean, color='black', label=f'all available: mean={mean:.3g}, SD={std:.3g}, n={len(finite)}/{len(runs)}')
            ax.axhspan(mean-std, mean+std, color='gray', alpha=0.2)
        for i, value in enumerate(values):
            if not np.isfinite(value):
                ax.text(i, 0, 'N/A', ha='center', color='red')
        ax.set_title(metric)
        ax.set_xticks(np.arange(len(runs)))
        ax.set_xticklabels([run['path'].stem for run in runs], rotation=45, ha='right')
    fig.suptitle('Run comparison: blue=success, red=failed/unknown; failures remain included')
    save_figure(fig, output/'runs_comparison.png')


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--controller', default='stock', type=safe_name)
    parser.add_argument('--scenario', default='straight_30m', type=safe_name)
    parser.add_argument('--results-dir', type=Path, default=ROOT/'results')
    parser.add_argument('--csv', type=Path, help='Analyze a single CSV, including legacy baseline CSVs')
    parser.add_argument('--output-dir', type=Path)
    parser.add_argument('--acceleration-source', choices=['localization', 'carla'], default='localization',
                        help='One source for every run; missing values remain NaN (no fallback)')
    args = parser.parse_args()
    directory = args.csv.parent if args.csv else args.results_dir/args.controller/args.scenario
    paths = [args.csv] if args.csv else sorted(directory.glob('run_*.csv'))
    if not paths:
        parser.error(f'No run CSV files in {directory}')
    output = args.output_dir or directory/'analysis'
    output.mkdir(parents=True, exist_ok=True)
    runs = [load_run(path, args.acceleration_source) for path in paths]
    write_summary(runs, output)
    plot_runs(runs, output)
    print((output/'summary.txt').read_text().split('\n')[0])
    print(f'Analysis: {output.resolve()}')


if __name__ == '__main__':
    main()
