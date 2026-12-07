"""Join the saved planning freshness gaps to overlapping Gazebo phase spans."""

import argparse
from collections import Counter
from itertools import pairwise
import json
from pathlib import Path
import sys

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.with_name('2026-12-07_workstation_preupdate')))
from summarize import read_spans, samples


def align(run):
    audit = json.loads((run/'phase-audit.json').read_text())
    violations = [event for event in audit['gaps_over_100_ms'] if event['phase'] == 'planning']
    arms = [event for event in violations if
            (event['stream'], event['metric']) == ('native/arm', 'dds_source_gap')]
    observers = {(event['before_sim_ns'], event['after_sim_ns']): event for event in violations if
                 (event['stream'], event['metric']) == ('observer', 'source_gap')}
    with (run/'phases.bin').open('rb') as trace:
        steps = list(samples(trace))
    with (run/'phases.waits.txt').open() as trace:
        reports = read_spans(trace)
    results = []
    for arm in arms:
        observer = observers[(arm['before_sim_ns'], arm['after_sim_ns'])]
        start = min(arm['start_mono_ns'], observer['start_mono_ns'])
        stop = max(arm['end_mono_ns'], observer['end_mono_ns'])
        spans = []
        totals = Counter()
        for previous, step in pairwise(steps):
            if previous['post_ns'] >= stop:
                break
            if step['post_ns'] <= start:
                continue
            for phase, begin, end in (
                ('between_steps', previous['post_ns'], step['pre_ns']),
                ('preupdate', step['pre_ns'], step['physics_start_ns']),
                ('update', step['physics_start_ns'], step['physics_end_ns']),
                ('after_update', step['physics_end_ns'], step['post_ns']),
            ):
                overlap = min(stop, end) - max(start, begin)
                if overlap <= 0:
                    continue
                totals[phase] += overlap
                spans.append(dict(iteration=step['iteration'], phase=phase, begin_ns=begin,
                                  end_ns=end, overlap_ms=overlap/1e6, wall_ms=(end-begin)/1e6,
                                  update_cpu_ms=step['physics_cpu_ns']/1e6 if phase == 'update' else None))
        packets = {i: packet for i, packet in reports.items()
                   if packet['start_ns'] < stop and packet['end_ns'] > start}
        results.append(dict(arm=arm, observer=observer, joined_window_ns=[start, stop],
                            completed_iterations=[step['iteration'] for step in steps
                                                  if start <= step['physics_end_ns'] <= stop],
                            phase_overlap_ms={phase: ns/1e6 for phase, ns in totals.items()},
                            spans=sorted(spans, key=lambda row: row['overlap_ms'], reverse=True),
                            overlapping_preupdate_packets=packets))
    return results


if __name__ == '__main__':
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument('saved_run', type=Path)
    print(json.dumps(align(cli.parse_args().saved_run), indent=2))
