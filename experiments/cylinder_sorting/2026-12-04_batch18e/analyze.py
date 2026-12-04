"""Recover Batch 18B timing and check faster lift limits against its archived paths."""
import argparse
import json
from pathlib import Path
import sys
import tarfile

from rclpy.serialization import deserialize_message
from trajectory_msgs.msg import JointTrajectory

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent / '2026-12-01_batch16'))
import one_cycle as w


def historical(archive):
    with tarfile.open(archive) as source:
        record = json.load(source.extractfile('qualification.json'))
        phases = {phase['stage']: {} for phase in record['stages']}
        stages = {}
        sim_bounds = []
        for line in source.extractfile('qualification.trace.jsonl'):
            item = json.loads(line)
            stage = item.get('stage')
            event = item.get('event')
            if stage not in phases:
                continue
            data = stages.setdefault(stage, {})
            if event == 'phase_start':
                data['start'] = item['wall_monotonic_s']
            elif event == 'controller_feedback':
                data.setdefault('first', item)
                data['last'] = item
                sim_bounds.append(item['sim_stamp'])
            elif event == 'controller_end':
                data['end'] = item['wall_monotonic_s']
        for name, data in stages.items():
            if all(k in data for k in ('start','end','first','last')):
                first, last = data['first'], data['last']
                phases[name] = {
                    'stage_start_through_controller_end_wall_s': data['end'] - data['start'],
                    'feedback_wall_span_s': last['wall_monotonic_s'] - first['wall_monotonic_s'],
                    'feedback_sim_span_s': last['sim_stamp'] - first['sim_stamp'],
                }

        lifts = {}
        for number, name, durations in ((3, 'first_lift', (8., 4., 2.)),
                                        (4, 'extra_lift', (18., 9., 4.5))):
            member = f'qualification.candidates/fast_07.trajectory_{number:02d}.cdr'
            path = deserialize_message(source.extractfile(member).read(), JointTrajectory)
            original = w.p.time_seconds(path.points[-1])
            if original != durations[0] or path.joint_names != w.p.ARM:
                raise RuntimeError('Historical lift path identity check failed')
            lifts[name] = []
            for duration in durations:
                retimed, scale, (velocity, acceleration) = w.scaled_timing(path, .07, .25, duration/original)
                samples = w.p.replay(retimed, lambda _: None, .07, .25, .02*min(1., scale))
                lifts[name].append({'requested_duration_s': duration,
                                    'checked_duration_s': w.p.time_seconds(retimed.points[-1]),
                                    'peak_velocity_rad_s': float(velocity),
                                    'peak_acceleration_rad_s2': float(acceleration), 'samples': samples})
    return {'reference_wall_s': record['wall_time_s'], 'planning_wall_s': record['planning_wall_s'],
            'hold_wall_s': record['hold_duration_s'], 'phase_timing': phases,
            'first_to_last_action_feedback_sim_s': max(sim_bounds)-min(sim_bounds),
            'offline_lift_limit_replay': lifts}


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('output', type=Path)
    args = parser.parse_args()
    archive = HERE.parent / '2026-12-03_batch18b' / 'retry_evidence.tar.gz'
    args.output.write_text(json.dumps(historical(archive), indent=2, allow_nan=False) + '\n')
