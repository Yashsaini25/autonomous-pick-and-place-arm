"""Quantify the fixed-wrist test using measured joints and the production gap geometry."""
import argparse
import json
import math
import sys
from pathlib import Path

import numpy as np

from summarize import read

BATCH = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(BATCH))
from reduced_gripper import JOINTS, ReducedGripper


def summarize(rows, settings, reference, closure):
    model = ReducedGripper()
    arm = dict(zip(model.kin.names, settings['arm_rad'], strict=True))
    axis = np.array(settings['grasp_axis_world'])
    axis /= np.linalg.norm(axis)
    positions = closure['endpoint_target_rad']
    for row in rows:
        joints = np.array([row[name] for name in JOINTS])
        values = model.base | arm | dict(zip(JOINTS, joints, strict=True))
        frames = model.kin.transforms(values)
        spans = []
        for name, origin, half in model.pads:
            transform = frames[name] @ origin
            center = float(transform[:3, 3] @ axis)
            radius = abs(transform[:3, :3].T @ axis) @ half
            spans.append((center - radius, center + radius))
        spans.sort()
        row['gap_mm'] = 1000 * (spans[1][0] - spans[0][1])
        row['endpoint_error_rad'] = float(max(abs(joints - positions)))
        row['command_error_rad'] = float(max(abs(joints - model.coordinates(row['target']))))
        if reference:
            row['payload_xy_drift_mm'] = 1000 * math.hypot(
                row['cylinder_x'] - reference['cylinder_x'], row['cylinder_y'] - reference['cylinder_y'])
            row['payload_z_drift_mm'] = 1000 * abs(row['cylinder_z'] - reference['cylinder_z'])
    settled = [row for row in rows if 2.25 <= row['time'] < 4.25]
    qualifying = None
    if reference:
        for first in settled:
            window = [row for row in settled
                      if first['time'] <= row['time'] <= first['time'] + .507]
            gaps = [row['gap_mm'] for row in window]
            if (window[-1]['time'] - first['time'] >= .5
                    and min(gaps) >= 19.5 and max(gaps) <= 20.6
                    and max(gaps) - min(gaps) <= .05
                    and all(row['endpoint_error_rad'] <= .01
                            and row['payload_xy_drift_mm'] < .5
                            and row['payload_z_drift_mm'] <= .5 for row in window)):
                qualifying = first['time']
                break
    last = rows[-1]
    return {
        'final_sim_time_s': last['time'],
        'peak_abs_motor_command_nm': max(abs(row['servo_torque']) for row in rows),
        'peak_angular_speed_rad_s': max(row['peak_speed'] for row in rows),
        'peak_linkage_constraint_error_rad': max(row['max_linkage_error'] for row in rows),
        'peak_active_closure_command_error_rad': max(
            row['command_error_rad'] for row in rows if .25 <= row['time'] < 2.25),
        'positive_constraint_integration_residual_j': last['numerical_added_energy'],
        'total_damping_work_j': last['damping_work'],
        'motor_work_j': last['motor_work'],
        'final_open_gap_mm': last['gap_mm'],
        'sample_3_s': min(rows, key=lambda row: abs(row['time']-3)),
        'peak_abs_endpoint_error_rad_in_2s_settling': max(row['endpoint_error_rad'] for row in settled),
        'min_endpoint_error_rad_in_2s_settling': min(row['endpoint_error_rad'] for row in settled),
        'payload_xy_drift_mm_during_closure_and_settling': (
            max(row['payload_xy_drift_mm'] for row in rows if row['time'] < 4.25)
            if reference else None),
        'payload_z_drift_mm_during_closure_and_settling': (
            max(row['payload_z_drift_mm'] for row in rows if row['time'] < 4.25)
            if reference else None),
        'max_upward_payload_displacement_mm': (
            1000 * max(row['cylinder_z'] - reference['cylinder_z'] for row in rows)
            if reference else None),
        'peak_payload_test_force_n': max(row.get('payload_test_force', 0) for row in rows),
        'first_bench_window_meeting_gap_tracking_and_displacement_at_s': qualifying,
    }


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('directory', type=Path)
    parser.add_argument('output', type=Path)
    args = parser.parse_args()
    settings = json.loads((BATCH / 'geometry_metrics.json').read_text())['inputs']
    history = json.loads((BATCH.parent /
                          '2026-12-03_batch18b/retry/qualification.json').read_text())
    closure = next(stage for stage in history['stages'] if stage['stage'] == 'closure')
    cases = {}
    for trace in sorted(args.directory.glob('rotary_*.csv')):
        name = trace.stem
        rows = read(trace)
        reference = min(rows, key=lambda row: abs(row['time'] - .20)) if name != 'rotary_unloaded' else None
        cases[name] = summarize(rows, settings, reference, closure)
        with (args.directory / (name + '.memory.jsonl')).open() as stream:
            cases[name]['minimum_available_memory_mib'] = min(
                json.loads(line)['available_kib'] for line in stream) / 1024
    args.output.write_text(json.dumps(cases, indent=2, allow_nan=False) + '\n')


if __name__ == '__main__':
    main()
