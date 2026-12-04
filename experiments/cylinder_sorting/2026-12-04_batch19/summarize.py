"""Export evidence-linked metrics and Wilson intervals from the Batch 19 journal."""
import argparse
from collections import Counter
import csv
import json
import math
from pathlib import Path
import statistics

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[2]
MANIFEST = HERE.parent / '2026-12-04_batch18e_continuation' / 'batch19_samples.csv'


def read(path, default=None):
    return json.loads(path.read_text()) if path.exists() else default


def events(path):
    if not path.exists():
        return []
    records = []
    with path.open() as stream:
        for line in stream:
            if line.endswith('\n'):
                records.append(json.loads(line))
    return records


def stage_result(stage):
    if not stage:
        return 'UNREACHED'
    return 'SUCCESS' if stage.get('success') else 'INCOMPLETE'


def trial_metrics(work, scheduled, guard_events, journal, interrupted):
    number = int(scheduled['trial'])
    label = f'trial_{number:02}'
    result = read(work / f'result_{number:02}.json')
    record = read(work / f'{label}.json', {})
    trace = events(work / f'{label}.trace.jsonl')
    memory = events(work / f'{label}.memory.jsonl')
    stages = record.get('stages', [])
    phases = {phase['stage']: phase for phase in stages}
    closure = phases.get('closure', {})
    drop = record.get('drop', {})
    cycle_time = record.get('cycle_timing', {})
    planning = record.get('planning_wall_s', {})
    count = len(list((work / f'{label}.candidates').glob('*.grasp.json')))
    boundary_events = [event for event in journal if result and
                       result['started_wall_unix_s'] <= event['wall_unix_s'] <= result['finished_wall_unix_s']]
    timeouts = [event for event in [*trace, *boundary_events] if
                any(word in str(event.get('error', '')).lower() for word in
                    ('timeout', 'timed out', 'did not answer', 'did not confirm', 'scene probe failed'))
                or (event.get('event') == 'request_finished' and event.get('confirmed') is False)]
    outcome = result['outcome'] if result else 'UNATTEMPTED'
    if result is None and (record or read(work / 'progress.json', {}).get('in_progress') == int(scheduled['trial'])):
        outcome = 'ABORTED' if interrupted else 'IN_PROGRESS'
    reason = (result or {}).get('reason') or record.get('stop_reason')
    if outcome == 'ABORTED' and result is None:
        reason = reason or 'Admitted trial has no terminal journal record'
    physical = (result or {}).get('physical_outcome')
    if physical is None and outcome in ('SUCCESS', 'FAILED', 'ABORTED'):
        physical = 'SUCCESS' if drop.get('settled') and drop.get('contained') else 'UNKNOWN'
    wrench = []
    if result:
        session = result['guard_session']
        if session not in guard_events:
            guard_events[session] = events(ROOT / 'logs' / 'actuator-guard' / session / 'guard_events.jsonl')
        wrench = [event['sample']['wrench'] for event in guard_events[session]
                  if result['started_wall_unix_s'] <= event['wall_unix_s'] <= result['finished_wall_unix_s']
                  and event['event'] in ('arm_observation', 'guard_fault_sample')]
    arm = [stage for stage in stages if stage.get('endpoint_joint_names', [None])[0] == 'joint_1']
    motion_stages = [stage for stage in stages if 'execution_wall_s' in stage]
    protocol_stages = [stage for stage in motion_stages if not stage['stage'].startswith('automatic recovery')]
    planning_s = [planning[name] for name in ('pickup_and_release', 'measured_carry') if name in planning]
    restart = next((event for event in journal if event.get('event') == 'recovery_reserved'
                    and event.get('next_trial') == number+1), None)
    recovered = any(event.get('event') == 'recovery_complete' and event.get('next_trial') == number+1
                    for event in journal)
    recovery = (result or {}).get('recovery')
    if restart:
        recovery = 'Stopped-host restart completed' if recovered else 'Stopped-host restart reserved'
    if any(event.get('event') == 'return_recovery_failed' and event.get('trial') == number
           for event in journal):
        recovery = 'Guarded return replan rejected before motion'
    if any(event.get('event') == 'return_recovery_complete' and event.get('trial') == number
           for event in journal):
        recovery = 'Guarded post-drop return and reset verified'
    return {
        **scheduled, 'outcome': outcome, 'physical_outcome': physical,
        'uninterrupted_success': outcome == 'SUCCESS' and not timeouts and not (result or {}).get('recovery'),
        'planning_result': ('SUCCESS' if 'planned_release' in record else
                            'REJECTED' if reason and ('planning' in reason.lower() or
                                                     'candidates' in reason.lower()) and count else
                            'INCOMPLETE' if count else 'UNREACHED'),
        'candidate_count': count if count else record.get('candidate_selection', {}).get('examined'),
        'grasp_stabilized': True if 'closure_gap_mm' in closure else (False if closure else None),
        'grasp_gap_mm': closure.get('closure_gap_mm'),
        'first_lift': ('SUCCESS' if 4 <= record['first_lift_mm'] <= 6 else 'FAILED')
        if 'first_lift_mm' in record else stage_result(phases.get('initial 5 mm lift')),
        'additional_lift': ('SUCCESS' if 23 <= record['total_lift_mm'] <= 27 else 'FAILED')
        if 'total_lift_mm' in record else stage_result(phases.get('extra 20 mm lift')),
        'first_lift_mm': record.get('first_lift_mm'), 'total_lift_mm': record.get('total_lift_mm'),
        'additional_lift_mm': record['total_lift_mm'] - record['first_lift_mm']
        if 'total_lift_mm' in record and 'first_lift_mm' in record else None,
        'carry': stage_result(phases.get('free-space carry')),
        'release': stage_result(phases.get('open for drop')),
        'settled': drop.get('settled'), 'contained': drop.get('contained'),
        'return_verified': record['saved_start_error_rad'] <= .002
        if 'saved_start_error_rad' in record else None,
        'saved_start_error_rad': record.get('saved_start_error_rad'),
        'reset_verified': record.get('reset_complete'),
        'planning_s': sum(planning_s) if planning_s else None,
        'motion_wall_s': sum(stage['execution_wall_s'] for stage in protocol_stages) if protocol_stages else None,
        'cycle_wall_s': cycle_time.get('wall_s'), 'cycle_sim_s': cycle_time.get('sim_s'),
        'real_time_factor': cycle_time.get('real_time_factor'), 'grasp_hold_s': record.get('hold_duration_s'),
        'peak_arm_tracking_rad': max((stage.get('peak_rad', 0) for stage in arm), default=None),
        'peak_arm_speed_rad_s': max((stage.get('measured_peak_velocity_rad_s', 0) for stage in arm), default=None),
        **{f'joint_{i+1}_peak_projected_reaction_nm': max((abs(row[i]) for row in wrench), default=None)
           for i in range(5)},
        'release_error_mm': record.get('release_error_mm'),
        'min_memory_available_mib': min((row['available_kib']/1024 for row in memory), default=None),
        'peak_runner_rss_mib': max((row['runner_rss_kib']/1024 for row in memory), default=None),
        'scene_timeouts_or_unconfirmed_replies': len(timeouts) if trace else None,
        'recovery': recovery, 'reason': reason,
        'fresh_reset_transactions': record.get('fresh_reset_transactions'),
        'identity': (result or {}).get('identity'), 'evidence': f'{label}.json' if record else None,
    }


def proportion(count, total):
    if not total:
        return {'n': count, 'total': total, 'rate': None, 'wilson_95': None}
    z = 1.959963984540054
    p = count / total
    d = 1 + z*z/total
    center = (p + z*z/(2*total))/d
    half = z * math.sqrt(p*(1-p)/total + z*z/(4*total**2))/d
    return {'n': count, 'total': total, 'rate': p,
            'wilson_95': [max(0., center-half), min(1., center+half)]}


def duration(values):
    return ({'n': len(values), 'mean': statistics.mean(values), 'median': statistics.median(values),
             'min': min(values), 'max': max(values),
             'sample_sd': statistics.stdev(values) if len(values) > 1 else None} if values else {'n': 0})


def summarize(rows, progress):
    attempted = [row for row in rows if row['outcome'] in ('SUCCESS', 'FAILED', 'ABORTED')]
    successes = [row for row in attempted if row['outcome'] == 'SUCCESS']
    physical = sum(row['physical_outcome'] == 'SUCCESS' for row in attempted)
    unknown = sum(row['physical_outcome'] == 'UNKNOWN' for row in attempted)
    count = len(attempted)
    return {
        'scheduled': len(rows), 'attempted': count, 'outcomes': dict(Counter(row['outcome'] for row in rows)),
        'planning_success': proportion(sum(r['planning_result'] == 'SUCCESS' for r in attempted), count),
        'physical_success_all_attempts': proportion(physical, count),
        'physical_success_determinate': proportion(physical, count-unknown),
        'unknown_physical_outcomes': unknown,
        'complete_protocol': proportion(len(successes), count),
        'complete_protocol_scheduled': proportion(len(successes), len(rows)),
        'uninterrupted_protocol': proportion(sum(r['uninterrupted_success'] for r in attempted), count),
        'by_colour': {
            colour: {'scheduled': sum(r['colour'] == colour for r in rows),
                     'attempted': sum(r['colour'] == colour for r in attempted),
                     'complete': sum(r['colour'] == colour for r in successes),
                     'physical_success': sum(r['colour'] == colour and r['physical_outcome'] == 'SUCCESS'
                                             for r in attempted)}
            for colour in ('red', 'green', 'blue')},
        'cycle_wall_s_completed': duration([r['cycle_wall_s'] for r in successes if r['cycle_wall_s'] is not None]),
        'cycle_sim_s_completed': duration([r['cycle_sim_s'] for r in successes if r['cycle_sim_s'] is not None]),
        'failure_reasons': dict(Counter(r['reason'] or 'Unspecified' for r in attempted if r['outcome'] != 'SUCCESS')),
        'recoveries_reserved': progress.get('automatic_recoveries', 0),
        'recovery_results': dict(Counter(r['recovery'] for r in attempted if r['recovery'])),
        'stop': progress.get('stopped'),
        'unattempted_trials': [int(r['trial']) for r in rows if r['outcome'] == 'UNATTEMPTED'],
    }


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output', type=Path, default=HERE / 'presentation')
    parser.add_argument('--run', type=Path, default=ROOT / 'log' / 'batch19')
    parser.add_argument('--interrupted', action='store_true',
                        help='count a journaled admission after verified worker termination as aborted')
    args = parser.parse_args()
    args.output.mkdir(parents=True, exist_ok=True)
    with MANIFEST.open(newline='') as src:
        cached = {}
        journal = events(args.run / 'events.jsonl')
        rows = [trial_metrics(args.run, row, cached, journal, args.interrupted) for row in csv.DictReader(src)]
    with (args.output / 'trials.csv').open('w', newline='') as dst:
        writer = csv.DictWriter(dst, fieldnames=list(rows[0]), lineterminator='\n')
        writer.writeheader()
        writer.writerows(rows)
    with (args.output / 'unattempted.csv').open('w', newline='') as dst:
        fields = ['trial', 'colour', 'x_m', 'y_m', 'z_m', 'destination']
        writer = csv.DictWriter(dst, fieldnames=fields, lineterminator='\n', extrasaction='ignore')
        writer.writeheader()
        writer.writerows(row for row in rows if row['outcome'] == 'UNATTEMPTED')
    report = summarize(rows, read(args.run / 'progress.json', {}))
    (args.output / 'summary.json').write_text(json.dumps(report, indent=2, allow_nan=False) + '\n')


if __name__ == '__main__':
    main()
