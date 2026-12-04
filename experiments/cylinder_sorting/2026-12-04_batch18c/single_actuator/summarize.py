"""Summarize recorded Gazebo measurements and distinguish bench gates."""
import argparse
import csv
import json
from pathlib import Path


def read(path):
    with path.open() as stream:
        return [{key: float(value) for key, value in row.items()}
                for row in csv.DictReader(stream)]


def at(rows, time):
    return min(rows, key=lambda row: abs(row['time'] - time))


def summarize(rows):
    last = rows[-1]
    pull = [row for row in rows if row['payload_test_force'] > 0]
    return {
        'samples': len(rows),
        'peak_abs_servo_command_nm': max(abs(r['torque']) for r in rows),
        'peak_abs_constraint_spring_n': max(abs(r['spring_force']) for r in rows),
        'peak_abs_constraint_damping_n': max(abs(r['damping_force']) for r in rows),
        'peak_abs_linkage_error_mm': 1000 * max(abs(r['linkage_error']) for r in rows),
        'peak_motor_to_rail_work_difference_j': max(
            abs(r['motor_work'] - r['mapped_work']) for r in rows),
        'positive_coupling_integration_residual_j': last['coupling_added_energy'],
        'final_rail_work_balance_residual_j': (
            last['mapped_work'] + last['load_work'] + last['spring_work']
            + last['coupling_damping_work'] + last['rail_damping_work']
            - last['kinetic_energy']),
        'peak_wrench_normal_n': [
            max(r[key] for r in rows) for key in ('left_normal', 'right_normal')],
        'snapshots': {str(t): at(rows, t) for t in (0.05, 2.8, 4.8, 6.8, 8.8, last['time'])},
        'payload_pull': {
            'peak_applied_upward_n': max((row['payload_test_force'] for row in pull), default=0),
            'max_upward_displacement_mm': 1000 * max(row['cylinder_z'] - rows[0]['cylinder_z'] for row in rows),
            'actuation_work_j': last['payload_test_work'],
        },
        'saturated_sample_count': sum(abs(r['torque']) >= .17 - 1e-8 for r in rows),
        'peak_payload_lateral_displacement_mm': 1000 * max(
            abs(r['cylinder_x'] - rows[0]['cylinder_x']) for r in rows),
    }


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('directory', type=Path)
    parser.add_argument('output', type=Path)
    args = parser.parse_args()
    cases = {}
    for name in ('unloaded', 'loads', 'centered', 'offset', 'friction', 'friction_control'):
        if not (args.directory / (name + '.csv')).exists():
            continue
        data = read(args.directory / (name + '.csv'))
        cases[name] = summarize(data)
        with (args.directory / (name + '.memory.jsonl')).open() as stream:
            samples = [json.loads(line) for line in stream]
        cases[name]['minimum_available_memory_mib'] = min(
            row['available_kib'] for row in samples) / 1024
    args.output.write_text(json.dumps(cases, indent=2) + '\n')


if __name__ == '__main__':
    main()
