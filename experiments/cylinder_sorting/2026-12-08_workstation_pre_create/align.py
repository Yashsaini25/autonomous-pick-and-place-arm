"""Align verification intervals, feedback gaps, PostUpdate workers and scheduler samples."""

import argparse
from collections import Counter
from itertools import pairwise
import json
from pathlib import Path
import sys

HERE = Path(__file__).resolve().parent
sys.path[:0] = [
    str(HERE.with_name('2026-12-08_workstation_initial_arm_three_color')),
    str(HERE.with_name('2026-12-06_workstation_memory_5gb')),
]
from analyze_workers import report
from audit import analyze


def overlap(a, b, start, stop):
    return max(0, min(b, stop)-max(a, start))


def worker_packets(lines):
    for line in lines:
        row = report(line)
        fields = line.split()
        row['start_barrier_entry_ns'], row['start_barrier_exit_ns'] = (
            int(token.split('=', 1)[1]) for token in fields[6:8])
        callbacks = {}
        for sample in fields[9:]:
            tid, _, _, begin, end, *_ = sample.split(',')
            callbacks[int(tid)] = int(begin), int(end)
        for worker in row['workers']:
            worker['callback_begin_ns'], worker['callback_end_ns'] = callbacks[worker['tid']]
        yield row


def scheduler_window(rows, start, stop):
    during = [row for row in rows if start <= row['monotonic_ns'] <= stop]
    before = next((row for row in reversed(rows) if row['monotonic_ns'] < start), None)
    after = next((row for row in rows if row['monotonic_ns'] > stop), None)
    delta = None
    if len(during) >= 2:
        first, last = during[0], during[-1]
        runtime, runnable_wait, slices = (b-a for a, b in zip(first['schedstat'], last['schedstat'], strict=True))
        if min(runtime, runnable_wait, slices) >= 0:
            delta = dict(runtime_ms=runtime/1e6, runnable_wait_ms=runnable_wait/1e6, slices=slices,
                         first_sample_ns=first['monotonic_ns'], last_sample_ns=last['monotonic_ns'])
    spacing = [(b['monotonic_ns']-a['monotonic_ns'])/1e6 for a,b in pairwise(rows)
               if overlap(a['monotonic_ns'], b['monotonic_ns'], start, stop)]
    return dict(before=before, samples=during, after=after, states=Counter(r['state'] for r in during),
                wait_channels=Counter(r['wait_channel'] for r in during), counter_delta_inside=delta,
                max_overlapping_sample_interval_ms=max(spacing, default=None))


def align(run):
    audit = analyze(run)
    timeline = audit['timeline_ns']
    start, stop = timeline['staging_start'], timeline.get('pre_create_verified', timeline['capture_stop_requested'])
    checks = {
        label: (timeline[f'{label}_start'], timeline[f'{label}_end'])
        for label in ('moveit_collision', 'tray_clearance', 'fixture_pose_readback')
        if f'{label}_start' in timeline and f'{label}_end' in timeline
    }
    with (run/'phases.waits.txt').open() as trace:
        packets = list(worker_packets(trace))
    with (run/'scheduler.jsonl').open() as trace:
        scheduler = [row for line in trace if 'schedstat' in (row := json.loads(line))]
    for row in scheduler:
        row['monotonic_ns'] = round(row['wall_s']*1e9)

    windows = []
    for event in sorted(audit['gaps_over_100_ms'], key=lambda row: row['start_mono_ns']):
        a, b = event['start_mono_ns'], event['end_mono_ns']
        if not overlap(a, b, start, stop) or event['metric'].startswith('source_to_'):
            continue
        if windows and a <= windows[-1]['end_ns']:
            windows[-1]['end_ns'] = max(windows[-1]['end_ns'], b)
            windows[-1]['events'].append(event)
        else:
            windows.append(dict(start_ns=a, end_ns=b, events=[event]))

    for window in windows:
        start_ns, end_ns = window['start_ns'], window['end_ns']
        window['check_overlap_ms'] = {name: overlap(a,b,start_ns,end_ns)/1e6 for name,(a,b) in checks.items()}
        window['main_thread_scheduler'] = scheduler_window(scheduler, start_ns, end_ns)
        matches = []
        for row in packets:
            startup = overlap(row['start_barrier_entry_ns'], row['start_barrier_exit_ns'], start_ns, end_ns)
            completion = overlap(row['main_wait_start_ns'], row['main_wait_end_ns'], start_ns, end_ns)
            callbacks = [dict(worker, overlap_ms=length/1e6) for worker in row['workers']
                         if (length := overlap(worker['callback_begin_ns'], worker['callback_end_ns'],
                                               start_ns, end_ns))]
            if startup or completion or callbacks:
                matches.append(dict(iteration=row['iteration'], kind=row['kind'],
                    start_barrier_overlap_ms=startup/1e6, completion_barrier_overlap_ms=completion/1e6,
                    last_arriving_worker=row['workers'][0], overlapping_callbacks=callbacks))
        window['postupdate_packets'] = matches
    return dict(verification_checks_ns=checks, profiler_packets=len(packets),
                scheduler_samples_during_verification=sum(start <= r['monotonic_ns'] <= stop for r in scheduler),
                gaps_over_100_ms=windows)


if __name__ == '__main__':
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument('capture', type=Path)
    print(json.dumps(align(cli.parse_args().capture), indent=2))
