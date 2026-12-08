"""Compare publisher-to-DDS receipt latency and independent observer source timing."""

import argparse
from bisect import bisect_right
from collections import defaultdict
import json
from pathlib import Path
from statistics import median
import sys

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.with_name('2026-12-08_workstation_initial_arm_three_color')))
from audit import analyze
from check_env import LONG_RUNNING, verify


def readback(run):
    audit = analyze(run)
    boundaries = audit['timeline_ns']
    phases = ('startup', 'staging', 'preflight', 'shutdown')
    starts = [boundaries[key] for key in
              ('simulator_start', 'staging_start', 'preflight_start', 'capture_stop_requested')]
    stop = boundaries['managed_shutdown_complete']
    delivery = defaultdict(list)
    invalid = defaultdict(int)
    for receiver in ('native', 'production'):
        with (run / f'{receiver}-early.txt').open() as stream:
            next(stream)
            for line in stream:
                name, _, callback, wall, source, receipt, _ = line.split()
                callback, wall, source, receipt = map(int, (callback, wall, source, receipt))
                key = f'{receiver}/{name}'
                if not 0 < source <= receipt <= wall:
                    phase = bisect_right(starts, callback) - 1
                    if phase >= 0 and callback <= stop:
                        invalid[phase, key] += 1
                    continue
                monotonic_receipt = callback - (wall - receipt)
                phase = bisect_right(starts, monotonic_receipt) - 1
                if phase >= 0 and monotonic_receipt <= stop:
                    delivery[phase, key].append((receipt - source) / 1e6)
    output = {}
    for index, phase in enumerate(phases):
        streams = {}
        for (window, name), rows in sorted(delivery.items()):
            if window != index:
                continue
            rows.sort()
            streams[name] = dict(samples=len(rows), p50_ms=median(rows),
                                 p95_ms=rows[95*(len(rows)-1)//100], max_ms=rows[-1],
                                 over_100_ms=sum(value > 100 for value in rows))
        source = audit['phase_summaries'].get(phase, {}).get('observer', {}).get('source_gap')
        output[phase] = dict(publisher_to_dds_receipt=streams,
                             invalid_dds_timestamps={name: count for (window, name), count in
                                                     sorted(invalid.items()) if window == index},
                             observer_source_gap=source)
    return output


def compare(default, udp):
    for file in ('initial-scene-layout.json','library-checksums.txt','update-build-checksums.txt'):
        if (default/file).read_bytes() != (udp/file).read_bytes():
            raise ValueError(f'Matched captures disagree on {file}')
    reports = {}
    for case, path in [('default-dds', default), ('udpv4', udp)]:
        if (path/'experiment-exit.txt').read_text().strip() != '0':
            raise ValueError(f'{case} did not complete the staging workload')
        for file in ('dds-transport.json','dds-receivers-before-launch.json','dds-managed-before-staging.json'):
            environment = json.loads((path/file).read_text())
            participants = environment['environments']
            required = {'launcher'}
            if file != 'dds-transport.json':
                required.update(('native_receiver', 'production_receiver'))
            if environment['case'] != case or not required <= participants.keys():
                raise ValueError(f'{case} has unexpected participant environments')
            verify(case, participants)
            if file == 'dds-managed-before-staging.json':
                robot_stack = environment.get('robot_stack') or {}
                identities = environment.get('identities', {})
                if (robot_stack.get('status') != 'exited_cleanly' or not robot_stack.get('controllers_active')
                        or not all(any(label.startswith(f'{name}[') for label in identities)
                                   for name in LONG_RUNNING)):
                    raise ValueError(f'{case} has incomplete managed environment and identity evidence')
        for file in ('affinity-before-staging.json','affinity-after-workload.json'):
            if json.loads((path/file).read_text())['config']['case'] != 'default':
                raise ValueError(f'{case} did not use default affinity')
        reports[case] = readback(path)
    return reports


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('default',type=Path)
    parser.add_argument('udp',type=Path)
    args = parser.parse_args()
    print(json.dumps(compare(args.default,args.udp),indent=2))
