"""Validate PostUpdate timing records and identify the last arriving workers."""

import argparse
from collections import Counter
import json
from pathlib import Path

NS_PER_MS = 1_000_000


def report(line):
    received, pid, start, end, kind, cycle, entry, release, count, *samples = line.split()
    received, pid, start, end = map(int, (received, pid, start, end))
    cycle, entry, release, count = (int(token.split('=', 1)[1])
                                    for token in (cycle, entry, release, count))
    if not entry <= release <= start <= end <= received or len(samples) != count:
        raise ValueError(f'Invalid or incomplete barrier record for cycle {cycle}')
    workers = []
    for sample in samples:
        tid, iteration, wake, begin, finish, cpu, arrival, callback = sample.split(',')
        tid, iteration, wake, begin, finish, cpu, arrival = map(
            int, (tid, iteration, wake, begin, finish, cpu, arrival))
        if not entry <= wake <= begin <= finish <= arrival <= end:
            raise ValueError(f'Invalid worker timing for cycle {cycle}, TID {tid}')
        workers.append(dict(tid=tid, iteration=iteration, callback=callback, arrival_ns=arrival,
                            wake_ns=wake, callback_start_ns=begin, callback_end_ns=finish,
                            wake_after_main_start_ms=(wake-entry)/NS_PER_MS,
                            before_callback_ms=(begin-wake)/NS_PER_MS,
                            callback_wall_ms=(finish-begin)/NS_PER_MS,
                            callback_cpu_ms=cpu/NS_PER_MS,
                            after_callback_ms=(arrival-finish)/NS_PER_MS))
    if len({w['iteration'] for w in workers}) != 1 or len({w['tid'] for w in workers}) != count:
        raise ValueError(f'Worker iteration or thread mismatch for cycle {cycle}')
    workers.sort(key=lambda w: w['arrival_ns'], reverse=True)
    return dict(kind=kind, pid=pid, cycle=cycle, iteration=workers[0]['iteration'],
                main_start_barrier_entry_ns=entry, main_start_barrier_release_ns=release,
                main_wait_start_ns=start, main_wait_end_ns=end,
                main_wait_ms=(end-start)/NS_PER_MS,
                start_barrier_ms=(release-entry)/NS_PER_MS,
                last_worker_to_main_exit_ms=(end-workers[0]['arrival_ns'])/NS_PER_MS,
                last_to_next_arrival_ms=((workers[0]['arrival_ns']-workers[1]['arrival_ns'])/NS_PER_MS
                                         if count > 1 else None),
                workers=workers)


def summarize(lines):
    rows = [report(line) for line in lines]
    coverage = [row for row in rows if row['kind'] == 'postupdate_coverage']
    stalled = [row for row in rows if row['kind'] == 'postupdate_stop']
    if not coverage:
        raise ValueError('No PostUpdate worker coverage records')
    if len({(row['pid'], row['cycle']) for row in rows}) != len(rows):
        raise ValueError('Duplicate PostUpdate cycle records')
    longest = sorted(stalled, key=lambda row: row['main_wait_ms'], reverse=True)
    worker_types = sorted({worker['callback'] for row in coverage for worker in row['workers']})
    return dict(coverage_records=len(coverage), worker_types=worker_types,
                slow_waits=len(stalled),
                last_worker_for_slow_waits=Counter(row['workers'][0]['callback'] for row in stalled),
                slow_wait_records=longest)


if __name__ == '__main__':
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument('trace', type=Path)
    args = cli.parse_args()
    with args.trace.open() as trace:
        print(json.dumps(summarize(trace), indent=2))
