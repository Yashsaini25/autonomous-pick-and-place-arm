"""Join stationary publication gaps to timed checks, Update callbacks and scheduler samples."""

import argparse
import json
from pathlib import Path
import sys

HERE = Path(__file__).resolve().parent
sys.path[:0] = [str(HERE.with_name(name)) for name in (
    '2026-12-08_workstation_pre_create',
    '2026-12-07_workstation_update_profile',
    '2026-12-08_workstation_initial_arm_three_color',
)]
from align import overlap, scheduler_window
from audit import analyze
from summarize import read_spans, samples


def analyze_run(run):
    audit = analyze(run)
    timing = audit['timeline_ns']
    sections = {name: (timing[f'{name}_start'], timing[f'{name}_end'])
                for name in ('feedback_receiver','initial_feedback_wait','plan_green','plan_red','plan_blue')
                if f'{name}_start' in timing and f'{name}_end' in timing}
    with (run/'phases.waits.txt').open() as stream:
        packets = read_spans(stream)
    with (run/'phases.bin').open('rb') as stream:
        phases = list(samples(stream))
    with (run/'scheduler.jsonl').open() as stream:
        scheduler = [row for line in stream if 'schedstat' in (row := json.loads(line))]
    for row in scheduler:
        row['monotonic_ns'] = round(row['wall_s']*1e9)
    gaps = [event for event in audit['gaps_over_100_ms'] if
            (event['stream'], event['metric']) in {
                ('native/arm','dds_source_gap'), ('observer','source_gap'), ('physics','source_gap')}]
    for gap in gaps:
        start, stop = gap['start_mono_ns'], gap['end_mono_ns']
        gap['section_overlap_ms'] = {name: ns/1e6 for name,(a,b) in sections.items()
                                     if (ns := overlap(a,b,start,stop))}
        gap['main_thread_scheduler'] = scheduler_window(scheduler, start, stop)
        updates = []
        for row in phases:
            a,b = row['physics_start_ns'],row['physics_end_ns']
            elapsed = overlap(a,b,start,stop)
            if not elapsed:
                continue
            packet = packets.get(row['iteration'])
            active = []
            for cb in packet['callbacks'] if packet else ():
                c,d = max(start,a,cb['start_ns']),min(stop,b,cb['end_ns'])
                if c < d:
                    active.append(dict(cb, overlap_ms=(d-c)/1e6,
                                       scheduler=scheduler_window(scheduler,c,d)))
            updates.append(dict(iteration=row['iteration'], update_overlap_ms=elapsed/1e6,
                                update_wall_ms=(b-a)/1e6, update_thread_cpu_ms=row['physics_cpu_ns']/1e6,
                                callback_packet=packet['kind'] if packet else None, callbacks=active,
                                unassigned_update_ms=elapsed/1e6-sum(cb['overlap_ms'] for cb in active)))
        gap['updates'] = sorted(updates,key=lambda row:row['update_overlap_ms'],reverse=True)
    return dict(timed_sections_ns=sections, scheduler_samples=len(scheduler), update_packets=len(packets),
                gaps_over_100_ms=gaps)


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('run', type=Path)
    print(json.dumps(analyze_run(parser.parse_args().run), indent=2))
