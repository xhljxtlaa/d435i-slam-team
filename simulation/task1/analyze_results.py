#!/usr/bin/env python3
"""Compute task-one hover metrics directly from completed SITL recordings."""
import argparse
import csv
import hashlib
import json
from pathlib import Path
import subprocess

import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from pyulog import ULog


def read_trial(folder):
    result = json.loads((folder / 'result.json').read_text())
    if not result['completed']:
        raise RuntimeError('Incomplete trial')
    with (folder / 'trajectory.csv').open() as stream:
        rows = list(csv.DictReader(stream))
    def column(name):
        return np.array([float(r[name]) for r in rows])
    target_z = column('target_z')
    final_target_z = target_z[np.flatnonzero(np.isfinite(target_z))[-1]]
    initial_z = final_target_z + result['height_m']
    step = np.flatnonzero(np.isfinite(target_z) & (abs(target_z - final_target_z) < .001))[0]
    timestamps = column('timestamp_sample_us') / 1e6
    time = timestamps - timestamps[step]
    mask = (time >= 0) & np.array([r['phase'] == 'takeoff_and_hold' for r in rows])
    t, height = time[mask], initial_z - column('z')[mask]
    target = initial_z - target_z[mask]
    desired = result['height_m']
    error = desired - height
    steady = t >= t[-1] - 5
    horizontal = np.hypot(column('x')[mask] - column('target_x')[mask],
                          column('y')[mask] - column('target_y')[mask])
    crossing = lambda level: float(t[np.flatnonzero(height >= level)[0]]) if np.any(height >= level) else None
    t10, t90 = crossing(.1 * desired), crossing(.9 * desired)
    band = max(.02, .05 * desired)
    outside = np.flatnonzero(np.abs(error) > band)
    settling_index = int(outside[-1] + 1) if len(outside) else 0
    settling = float(t[settling_index]) if settling_index < len(t) and t[-1] - t[settling_index] >= 2 else None
    metrics = {
        'trial': folder.name, 'variant': result['variant'], 'gain': result['actual_gain'],
        'rise_10_90_s': t90-t10 if t10 is not None and t90 is not None else None,
        'time_to_90_s': t90, 'overshoot_m': max(0., float(np.max(height) - desired)),
        'overshoot_percent': max(0., float(np.max(height) - desired)) / desired * 100,
        'settling_5percent_s': settling, 'steady_mean_error_m': float(np.mean(error[steady])),
        'steady_height_rmse_m': float(np.sqrt(np.mean(error[steady]**2))),
        'steady_height_std_m': float(np.std(height[steady])),
        'steady_peak_to_peak_m': float(np.ptp(height[steady])),
        'steady_horizontal_rmse_m': float(np.sqrt(np.mean(horizontal[steady]**2))),
        'duration_after_step_s': float(t[-1]), 'samples_after_step': int(len(t)),
    }
    logs = sorted((folder / 'rootfs/log').rglob('*.ulg'))
    motor_time, motors = None, None
    if logs:
        log = ULog(str(logs[-1]), ['trajectory_setpoint', 'actuator_motors'])
        trajectory = log.get_dataset('trajectory_setpoint').data
        native_step = trajectory['timestamp'][np.flatnonzero(trajectory['position[2]'] < initial_z - .1)[0]]
        motor = log.get_dataset('actuator_motors').data
        motor_time = (motor['timestamp'].astype(float) - native_step) / 1e6
        motors = np.column_stack([motor[f'control[{i}]'] for i in range(4)])
        with (folder / 'motor_output.csv').open('w', newline='') as output:
            writer = csv.writer(output)
            writer.writerow(['time_after_step_s', 'motor0', 'motor1', 'motor2', 'motor3'])
            writer.writerows(zip(motor_time, *motors.T))
    return metrics, (t, height, target, horizontal, motor_time, motors)


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('results', type=Path)
    args = parser.parse_args()
    trials = sorted(p.parent for p in args.results.glob('*/result.json'))
    if not trials:
        raise RuntimeError('No completed trial results')
    metrics, recordings = [], {}
    for trial in trials:
        summary, recording = read_trial(trial)
        metrics.append(summary)
        recordings[trial.name] = recording
    with (args.results / 'metrics.csv').open('w', newline='') as output:
        writer = csv.DictWriter(output, fieldnames=list(metrics[0]))
        writer.writeheader()
        writer.writerows(metrics)
    (args.results / 'metrics.json').write_text(json.dumps(metrics, indent=2))
    colors = {'baseline': '#1f77b4', 'modified': '#d62728'}
    fig, axes = plt.subplots(3, 1, figsize=(11, 10), sharex=True)
    for row in metrics:
        t, height, target, horizontal, motor_time, motors = recordings[row['trial']]
        color = colors[row['variant']]
        label = f"{row['trial']}, Kp={row['gain']:g}"
        axes[0].plot(t, height, color=color, alpha=.75, label=label)
        axes[1].plot(t, horizontal, color=color, alpha=.7)
        if motor_time is not None:
            valid = (motor_time >= 0) & (motor_time <= t[-1])
            axes[2].plot(motor_time[valid], np.mean(motors[valid], axis=1), color=color, alpha=.7)
    desired = json.loads((trials[0] / 'result.json').read_text())['height_m']
    axes[0].axhline(desired, color='black', linestyle='--', linewidth=1, label='Height target')
    axes[0].axhspan(desired-.025, desired+.025, color='grey', alpha=.12)
    axes[0].set_ylabel('Relative height (m)')
    axes[0].legend(ncol=2, fontsize=8)
    axes[1].set_ylabel('Horizontal error (m)')
    axes[2].set_ylabel('Mean motor command')
    axes[2].set_xlabel('Time after height setpoint step (s)')
    for axis in axes:
        axis.grid(alpha=.3)
    fig.suptitle('Task 1: PX4 SITL + Gazebo Classic + course hover controller')
    fig.tight_layout()
    fig.savefig(args.results / 'hover_comparison.png', dpi=180)
    plt.close(fig)
    groups = {}
    for variant in ['baseline', 'modified']:
        selected = [m for m in metrics if m['variant'] == variant]
        if not selected:
            continue
        groups[variant] = {}
        for key in ['rise_10_90_s', 'time_to_90_s', 'overshoot_m', 'overshoot_percent', 'settling_5percent_s',
                    'steady_mean_error_m', 'steady_height_rmse_m', 'steady_peak_to_peak_m', 'steady_horizontal_rmse_m']:
            values = [m[key] for m in selected if m[key] is not None]
            groups[variant][key] = {'mean': float(np.mean(values)) if values else None,
                                    'std': float(np.std(values)) if values else None, 'valid_trials': len(values)}
    (args.results / 'aggregate.json').write_text(json.dumps(groups, indent=2))
    fields = ['rise_10_90_s', 'overshoot_m', 'steady_height_rmse_m', 'steady_peak_to_peak_m']
    fig, axes = plt.subplots(1, 4, figsize=(13, 3.7))
    for axis, field in zip(axes, fields):
        variants = [v for v in groups if groups[v][field]['mean'] is not None]
        values = [groups[v][field]['mean'] for v in variants]
        labels = {'baseline': 'Baseline', 'modified': '+10% Kp'}
        axis.bar([labels[v] for v in variants], values, color=[colors[v] for v in variants], width=.6)
        axis.set_title(field.replace('_', ' '), fontsize=9)
        axis.grid(axis='y', alpha=.25)
    fig.tight_layout()
    fig.savefig(args.results / 'metric_comparison.png', dpi=180)
    plt.close(fig)
    print(json.dumps(groups, indent=2))


if __name__ == '__main__':
    main()
