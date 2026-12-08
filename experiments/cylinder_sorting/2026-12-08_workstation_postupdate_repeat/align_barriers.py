"""Join saved freshness gaps to phase markers, PostUpdate workers, and scheduler samples."""

import argparse
from bisect import bisect_right
from itertools import pairwise
import json
from pathlib import Path
import sys
import time

BASE = Path(__file__).resolve().parent.parent
sys.path[:0] = [str(BASE / folder) for folder in (
    '2026-12-06_workstation_memory_5gb',
    '2026-12-08_workstation_initial_arm_three_color',
    '2026-12-08_workstation_pre_create',
)]
from analyze_workers import report
from audit import analyze, samples
from align import scheduler_window


def timeline(path):
    return {name: int(stamp) for stamp, name in map(str.split, path.read_text().splitlines())}


def post_plan_duration(path):
    marks = timeline(path)
    duration = marks['capture_stop_requested'] - marks['planning_end']
    if not 0 < duration <= 10_000_000_000:
        raise ValueError('Reference post-plan capture interval is outside the bounded repeat window')
    return duration


def interval_union_ns(spans):
    end = total = 0
    for start, stop in sorted(spans):
        total += max(0, stop - max(start, end))
        end = max(end, stop)
    return total


def align_run(run):
    audit = analyze(run)
    marks = audit['timeline_ns']
    with (run/'phases.waits.txt').open() as stream:
        packets = [report(line) for line in stream
                   if line.split()[4:5] in (['postupdate_coverage'], ['postupdate_stop'])]
    coverage = [packet for packet in packets if packet['kind'] == 'postupdate_coverage']
    server, = [int(pid) for name, pid, _ in
               map(str.split, (run/'manifest-evidence.tsv').read_text().splitlines())
               if name == 'gazebo-server']
    if not coverage or {packet['pid'] for packet in packets} != {server}:
        raise ValueError('Missing PostUpdate coverage or unexpected server PID')
    if len({p['cycle'] for p in packets}) != len(packets):
        raise ValueError('Duplicate PostUpdate cycles')
    with (run/'phases.bin').open('rb') as stream:
        steps = list(samples(stream))
    ends = [step['post_ns'] for step in steps]
    with (run/'scheduler.jsonl').open() as stream:
        scheduler = [row for line in stream if 'schedstat' in (row := json.loads(line))]
    for row in scheduler:
        row['monotonic_ns'] = round(row['wall_s'] * 1e9)
    if not scheduler:
        raise ValueError('Missing main-thread scheduler samples')
    gaps = []
    for gap in audit['gaps_over_100_ms']:
        if gap['metric'].startswith('source_to_'):
            continue
        lo, hi = gap['start_mono_ns'], gap['end_mono_ns']
        if lo >= hi:
            continue
        sections = ['green', 'red', 'blue']
        plans = [color.upper()+'-1' for color in sections
                 if f'plan_{color}_start' in marks
                 and lo < marks.get(f'plan_{color}_end', marks['capture_stop_requested'])
                 and hi > marks[f'plan_{color}_start']]
        phase = 'post-plan' if marks.get('planning_end', hi) < hi <= marks['capture_stop_requested'] else gap['phase']
        phase_spans = []
        totals = dict(preupdate=0, update=0, after_update=0, between_steps=0)
        index = max(0, bisect_right(ends, lo)-1)
        for prior, current in pairwise(steps[index:bisect_right(ends, hi)+2]):
            for name, start, end in (
                ('between_steps', prior['post_ns'], current['pre_ns']),
                ('preupdate', current['pre_ns'], current['physics_start_ns']),
                ('update', current['physics_start_ns'], current['physics_end_ns']),
                ('after_update', current['physics_end_ns'], current['post_ns']),
            ):
                a, b = max(start, lo), min(end, hi)
                if a < b:
                    totals[name] += b-a
                    phase_spans.append(dict(phase=name, iteration=current['iteration'],
                        start_ns=start, end_ns=end, overlap_ms=(b-a)/1e6,
                        update_thread_cpu_ms=current['physics_cpu_ns']/1e6 if name=='update' else None))
        matched, barrier_intervals = [], []
        for packet in packets:
            entry, exit = packet['main_start_barrier_entry_ns'], packet['main_wait_end_ns']
            if hi <= entry or lo >= exit:
                continue
            waits = []
            for name, start, stop in (
                ('start_barrier', entry, packet['main_start_barrier_release_ns']),
                ('completion_barrier', packet['main_wait_start_ns'], exit),
            ):
                a, b = max(lo, start), min(hi, stop)
                if a < b:
                    barrier_intervals.append((a, b))
                    waits.append(dict(barrier=name, start_ns=start, end_ns=stop,
                                      overlap_ms=(b-a)/1e6,
                                      scheduler=scheduler_window(scheduler,a,b)))
            matched.append(dict(packet, barrier_overlaps=waits))
        covered = interval_union_ns(barrier_intervals)
        gaps.append(dict(gap, attribution_phase=phase, private_plans=plans,
            phase_totals_ms={name: ns/1e6 for name, ns in totals.items()},
            phase_marker_uncovered_ms=(hi-lo-sum(totals.values()))/1e6,
            phase_spans=sorted(phase_spans,key=lambda span:span['overlap_ms'],reverse=True),
            packets=matched, barrier_overlap_ms=covered/1e6,
            time_outside_recorded_barriers_ms=(hi-lo-covered)/1e6,
            scheduler=scheduler_window(scheduler,lo,hi)))
    return dict(server=server, coverage_count=len(coverage), packet_count=len(packets),
                scheduler_samples=len(scheduler), windows=gaps)


def main():
    cli = argparse.ArgumentParser(description=__doc__)
    commands = cli.add_subparsers(dest='command', required=True)
    for name in ('post-plan-duration', 'wait-post-plan'):
        command = commands.add_parser(name)
        command.add_argument('timeline', type=Path)
        if name == 'wait-post-plan':
            command.add_argument('duration_ns', type=int)
    command = commands.add_parser('align')
    command.add_argument('run', type=Path)
    args = cli.parse_args()
    if args.command == 'post-plan-duration':
        print(post_plan_duration(args.timeline))
    elif args.command == 'wait-post-plan':
        if not 0 < args.duration_ns <= 10_000_000_000:
            cli.error('post-plan duration must be positive and bounded')
        deadline = timeline(args.timeline)['planning_end'] + args.duration_ns
        time.sleep(max(0, deadline-time.monotonic_ns())/1e9)
    else:
        print(json.dumps(align_run(args.run), indent=2))


if __name__ == '__main__':
    main()
