"""Align startup ROS clock publications, launch events and optional early traces."""

import argparse
from bisect import bisect_left, bisect_right
from itertools import pairwise
import json
from pathlib import Path
import re
import sys

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.with_name('2026-12-06_workstation')))
from analyze_progression import samples

LIMIT_NS = 100_000_000
EVENTS = {
    'bridge_created': 'Creating GZ->ROS Bridge: [/clock',
    'robot_created': 'Entity creation successful.',
    'controller_manager_loading': 'Loading controller_manager',
    'resource_manager_waiting': 'Waiting RM to load and initialize hardware',
    'description_received': 'Received robot description from topic',
    'hardware_ready': 'Resource Manager has been successfully initialized',
    'controller_update_path_entered': 'Desired controller update period',
    'first_controller_active': 'Configured and activated joint_state_broadcaster',
}


def clock_rows(path, start, stop):
    rows = []
    with path.open() as stream:
        next(stream)
        for line in stream:
            if not line.startswith('clock '):
                continue
            stamp, mono, wall, source, received, seq = map(int, line.split()[1:])
            if start <= mono < stop:
                rows.append(dict(sim_ns=stamp, mono_ns=mono, wall_ns=wall, source_ns=source,
                                 receive_ns=received, publication_sequence=seq,
                                 source_mono_ns=source-(wall-mono) if source > 0 else None))
    return rows


def launch_events(run, offset):
    timestamps = {}
    for logfile in (*run.glob('*-robot-description.log'), *run.glob('*-robot-stack.log'),
                    *run.glob('*-gazebo-server.log')):
        for line in logfile.read_text().splitlines():
            for name, text in EVENTS.items():
                if text in line and (match := re.search(r'\[(\d+)\.(\d{9})\]', line)):
                    realtime = int(match[1])*10**9+int(match[2])
                    timestamps.setdefault(name, realtime-offset)
    return timestamps


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('run', type=Path)
    args = parser.parse_args()
    root = args.run
    timeline = {name: int(ns) for ns, name in map(str.split, (root/'timeline.txt').read_text().splitlines())}
    start = timeline['simulator_start']
    end = timeline.get('guard_ready', timeline['capture_stop_requested'])
    traces = {name: clock_rows(root/f'{name}-early.txt', start, end)
              for name in ('native', 'production')}
    phases = []
    if (root/'phases.bin').is_file():
        with (root/'phases.bin').open('rb') as trace:
            phases = list(samples(trace))
    physics_times = [row['physics_end_ns'] for row in phases]
    heartbeat = []
    if (root/'guest-clock.txt').is_file():
        with (root/'guest-clock.txt').open() as stream:
            index = next(stream).split().index('mono_ns')
            heartbeat = [int(line.split()[index]) for line in stream if line.endswith('\n')]
    gz_clock = {}
    if (root/'gazebo-clock.jsonl').is_file():
        for line in (root/'gazebo-clock.jsonl').read_text().splitlines():
            row = json.loads(line)
            if row['event'] == 'clock' and start <= row['monotonic_ns'] < end:
                gz_clock.setdefault(row['topic'], []).append(row)
    startup_log = (root/'startup.log').read_text() if (root/'startup.log').exists() else ''
    launch_mark = re.search(r'^gazebo_launch_mono_ns (\d+)$', startup_log, re.MULTILINE)
    server_launch = int(launch_mark[1]) if launch_mark else None

    def milliseconds_after_launch(timestamp):
        return (timestamp-server_launch)/1e6 if server_launch is not None and timestamp is not None else None

    first_clock = {}
    for receiver, messages in traces.items():
        first = messages[0] if messages else None
        first_clock[receiver] = dict(
            first=first,
            callback_after_startup_request_ms=(first['mono_ns']-start)/1e6 if first else None,
            callback_after_server_launch_ms=milliseconds_after_launch(first['mono_ns']) if first else None,
            source_after_server_launch_ms=milliseconds_after_launch(first['source_mono_ns']) if first else None)
    gazebo_clock = {}
    for topic, messages in gz_clock.items():
        gazebo_clock[topic] = dict(
            first=messages[0],
            first_callback_after_startup_request_ms=(messages[0]['monotonic_ns']-start)/1e6,
            first_callback_after_server_launch_ms=milliseconds_after_launch(messages[0]['monotonic_ns']),
            callback_gaps_over_100_ms=[
                dict(before=before, after=after, gap_ms=gap/1e6)
                for before, after in pairwise(messages)
                if (gap := after['monotonic_ns']-before['monotonic_ns']) > LIMIT_NS])
    output = {}
    for receiver, messages in traces.items():
        gaps = []
        for before, after in pairwise(messages):
            callback_gap = after['mono_ns']-before['mono_ns']
            a, b = before['source_mono_ns'], after['source_mono_ns']
            source_gap = after['source_ns']-before['source_ns'] if a is not None and b is not None else None
            if callback_gap <= LIMIT_NS and (source_gap is None or source_gap <= LIMIT_NS):
                continue
            offset = before['wall_ns']-before['mono_ns']
            events = launch_events(root, offset)
            covered = bool(physics_times and a is not None and b is not None and
                           physics_times[0] <= a <= b <= physics_times[-1])
            lo, hi = (bisect_right(physics_times,a), bisect_right(physics_times,b)) if covered else (0,0)
            steps = hi-lo if covered else None
            physical_bracket = phases[lo-1:hi+1] if covered else []
            gz_topics = {}
            if a is not None and b is not None:
                for topic, rows in gz_clock.items():
                    times = [row['monotonic_ns'] for row in rows]
                    lo, hi = bisect_left(times, a), bisect_right(times, b)
                    gz_topics[topic] = dict(before=rows[lo-1] if lo else None,
                                            inside=rows[lo:hi], after=rows[hi] if hi<len(rows) else None)
            gaps.append(dict(callback_gap_ms=callback_gap/1e6,
                             source_gap_ms=source_gap/1e6 if source_gap is not None else None,
                             consecutive=after['publication_sequence']==before['publication_sequence']+1,
                             before=before, after=after, milestones_mono_estimate_ns=events,
                             physics_covers_gap=covered, completed_physics_steps=steps,
                             physics_bracket=physical_bracket, gz_clock=gz_topics,
                             overlapping_guest_gaps_over_100_ms=[
                                 dict(start_ns=h0, end_ns=h1, gap_ms=(h1-h0)/1e6)
                                 for h0,h1 in pairwise(heartbeat)
                                 if a is not None and b is not None and h1-h0 > LIMIT_NS and a<h1 and h0<b
                             ]))
        output[receiver]=gaps
    print(json.dumps(dict(startup_window_mono_ns=[start,end], server_launch_mono_ns=server_launch,
                          first_ros_clock=first_clock, gazebo_clock=gazebo_clock,
                          first_physics_end_ns=physics_times[0] if physics_times else None,
                          gaps=output),indent=2))


if __name__ == '__main__':
    main()
