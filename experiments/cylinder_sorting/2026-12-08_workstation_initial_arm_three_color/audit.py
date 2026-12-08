"""Audit the complete stationary capture and assign intervals to workflow phases."""

import argparse
from bisect import bisect_right
from collections import defaultdict
from itertools import pairwise
import json
from pathlib import Path
import sys

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.with_name('2026-12-06_workstation')))
from analyze_progression import samples

LIMIT = 100_000_000


def analyze(run, *, dds_receipt_gaps=False):
    timeline = dict((label, int(stamp)) for stamp, label in
                    map(str.split, (run/'timeline.txt').read_text().splitlines()))
    labels = {
        'simulator_start': 'startup',
        'staging_start': 'staging',
        'preflight_start': 'preflight',
        'planning_start': 'planning',
        'capture_stop_requested': 'shutdown',
    }
    phases = [(timeline[key], label) for key, label in labels.items() if key in timeline]
    boundaries, names = zip(*phases)
    end = timeline.get('managed_shutdown_complete')
    report = {name: {} for name in names}
    violations = []

    def phase(stamp):
        index = bisect_right(boundaries, stamp) - 1
        if index < 0 or (end is not None and stamp > end):
            return None
        return names[index]

    def metric(stream, name, start, stop, duration=None, **context):
        label = phase(stop)
        if label is None:
            return
        elapsed = stop-start if duration is None else duration
        values = report[label].setdefault(stream, {})
        summary = values.setdefault(name, dict(samples=0, max_ms=None, over_100_ms=0))
        summary['samples'] += 1
        if summary['max_ms'] is None or elapsed/1e6 > summary['max_ms']:
            summary['max_ms'] = elapsed/1e6
        if elapsed > LIMIT:
            summary['over_100_ms'] += 1
            violations.append(dict(stream=stream, metric=name, phase=label,
                                   start_mono_ns=start, end_mono_ns=stop, elapsed_ms=elapsed/1e6,
                                   start_phase=phase(start), **context))

    def observed(stream, receive, stamp, sequence=None):
        label = phase(receive)
        if label is None:
            return None
        values = report[label].setdefault(stream, {})
        values['samples'] = values.get('samples', 0)+1
        values.setdefault('first', dict(monotonic_ns=receive, sim_ns=stamp, sequence=sequence))
        return values

    for receiver in ('native', 'production'):
        streams = defaultdict(list)
        with (run/f'{receiver}-early.txt').open() as trace:
            next(trace)
            for line in trace:
                name, *values = line.split()
                streams[name].append(tuple(map(int, values)))
        for name, rows in streams.items():
            stream = f'{receiver}/{name}'
            previous = advancing = None
            for row in rows:
                stamp, callback, wall, source, received, sequence = row
                values = observed(stream, callback, stamp, sequence)
                if values is not None and source > 0:
                    source_mono = callback-(wall-source)
                    metric(stream, 'source_to_callback', source_mono, callback, sequence=sequence)
                    if received > 0:
                        metric(stream, 'source_to_dds_receive', source_mono, callback, received-source,
                               sequence=sequence)
                if previous is not None:
                    prior_stamp, prior_cb, prior_wall, prior_source, prior_received, prior_seq = previous
                    context = dict(before_sim_ns=prior_stamp, after_sim_ns=stamp,
                                   before_sequence=prior_seq, after_sequence=sequence)
                    metric(stream, 'callback_gap', prior_cb, callback, **context)
                    if prior_source > 0 and source > 0:
                        metric(stream, 'dds_source_gap', prior_cb-(prior_wall-prior_source),
                               callback-(wall-source), source-prior_source, **context)
                    if dds_receipt_gaps and 0 < prior_received <= prior_wall and 0 < received <= wall:
                        metric(stream, 'dds_receipt_gap', prior_cb-(prior_wall-prior_received),
                               callback-(wall-received), received-prior_received, **context)
                    if values is not None and prior_seq > 0 and sequence > 0:
                        skipped = max(0, sequence-prior_seq-1)
                        values['missing_dds_sequences'] = values.get('missing_dds_sequences', 0)+skipped
                        values['dds_sequence_gaps'] = values.get('dds_sequence_gaps', 0)+int(skipped > 0)
                        values['dds_nonadvancing_sequences'] = values.get(
                            'dds_nonadvancing_sequences', 0)+int(sequence <= prior_seq)
                    if values is not None:
                        values['repeated_stamps'] = values.get('repeated_stamps', 0)+int(stamp == prior_stamp)
                        values['regressed_stamps'] = values.get('regressed_stamps', 0)+int(stamp < prior_stamp)
                if advancing is None or stamp > advancing[0]:
                    if advancing is not None:
                        metric(stream, 'advancing_stamp_gap', advancing[1], callback,
                               before_sim_ns=advancing[0], after_sim_ns=stamp)
                    advancing = row
                previous = row

    with (run/'gazebo-clock.jsonl').open() as trace:
        clocks = [json.loads(line) for line in trace]
    for row in clocks:
        observed('gazebo/clock', row['monotonic_ns'], row.get('sim_ns'))
    for a, b in pairwise(clocks):
        context = dict(before_sim_ns=a.get('sim_ns'), after_sim_ns=b.get('sim_ns'))
        metric('gazebo/clock', 'callback_gap', a['monotonic_ns'], b['monotonic_ns'], **context)
        if 'system_ns' in a and 'system_ns' in b:
            metric('gazebo/clock', 'system_stamp_gap', a['monotonic_ns'], b['monotonic_ns'],
                   b['system_ns']-a['system_ns'], **context)

    with (run/'phases.bin').open('rb') as trace:
        physics = [(r['physics_end_ns'],r['sim_ns'],r['iteration']) for r in samples(trace)]
    with (run/'phases.poses.txt').open() as trace:
        observer = [(r[0],r[4],r[3],r[2]) for line in trace
                    if (r := list(map(int, line.split(maxsplit=10)[:10])))[1] == 3]
    with (run/'guest-clock.txt').open() as trace:
        header = next(trace).split()
        column = header.index('mono_ns')
        guest = []
        incomplete_heartbeat_rows = 0
        for line in trace:
            fields = line.split()
            if not line.endswith('\n'):
                # Managed shutdown can terminate the recorder partway through its final write.
                incomplete_heartbeat_rows += 1
                continue
            if len(fields) != len(header):
                raise ValueError('Malformed complete row in guest heartbeat capture')
            guest.append((int(fields[column]), None, None))
    for stream, rows in [('physics', physics), ('observer', [r[1:] for r in observer]),
                         ('guest_heartbeat', guest)]:
        for stamp, sim, seq in rows:
            observed(stream, stamp, sim, seq)
        for a, b in pairwise(rows):
            metric(stream, 'source_gap', a[0], b[0], before_sim_ns=a[1], after_sim_ns=b[1])
            values = report[phase(b[0])][stream] if phase(b[0]) is not None else None
            if b[2] is not None and values is not None:
                values['missing_frames'] = values.get('missing_frames', 0)+max(0,b[2]-a[2]-1)
    for receive, source, sim, seq in observer:
        metric('observer', 'source_to_receipt', source, receive, sim_ns=sim, sequence=seq)
    for a, b in pairwise(observer):
        metric('observer', 'receipt_gap', a[0], b[0], before_sim_ns=a[2], after_sim_ns=b[2])
    return dict(timeline_ns=timeline, phase_summaries=report, gaps_over_100_ms=violations,
                incomplete_heartbeat_rows=incomplete_heartbeat_rows)


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('run', type=Path)
    parser.add_argument('--dds-receipt-gaps', action='store_true')
    args = parser.parse_args()
    print(json.dumps(analyze(args.run, dds_receipt_gaps=args.dds_receipt_gaps), indent=2))
