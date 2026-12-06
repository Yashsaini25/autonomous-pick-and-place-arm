"""Join direct controller-clock measurements to independent subscriber metadata."""

import argparse
from bisect import bisect_left, bisect_right
from collections import Counter, defaultdict
import json
from pathlib import Path
import struct

ROW = struct.Struct("=5Q5q")
KINDS = dict(enumerate((
    "config", "read", "manager_update", "manager_now", "clock_apply",
    "clock_take", "arm_update", "arm_publish", "clock_qos",
), start=1))
NS_MS = 1_000_000


def read_rows(trace):
    data = trace.read_bytes()
    if len(data) % (ROW.size * 16):
        raise ValueError("Clock trace has a partial packet")
    rows = list(ROW.iter_unpack(data))
    if any(row[3] not in KINDS for row in rows):
        raise ValueError("Unknown clock trace event kind")
    return rows


def millis(delta):
    return delta / NS_MS


def receipt_window(trace, stream, start, end):
    rows = []
    with trace.open() as instance:
        next(instance)
        for line in instance:
            fields = line.split()
            if not fields or fields[0] != stream or len(fields) != 7:
                continue
            stamp, mono, realtime, dds_source, received, seq = map(int, fields[1:])
            if start <= mono <= end:
                rows.append((stamp, mono, realtime, dds_source, received, seq))
    return dict(callbacks=len(rows), distinct_stamps=len({r[0] for r in rows}),
                first_sequence=rows[0][5] if rows else None,
                last_sequence=rows[-1][5] if rows else None,
                sequence_missing=sum(max(0, b[5]-a[5]-1) for a, b in zip(rows, rows[1:])
                                     if 0 < a[5] < b[5]),
                max_source_to_receive_ms=max((millis(r[4]-r[3]) for r in rows if 0 < r[3] <= r[4]), default=None),
                max_callback_gap_ms=max((millis(b[1]-a[1]) for a, b in zip(rows, rows[1:])), default=None))


def summarize(root, rows):
    by_kind = defaultdict(list)
    for row in sorted(rows, key=lambda row: row[1]):
        by_kind[KINDS[row[3]]].append(row)
    counts = Counter(KINDS[row[3]] for row in rows)
    if not all(counts[kind] for kind in KINDS.values()):
        raise RuntimeError(f"Incomplete clock probe coverage: {dict(counts)}")
    by_cycle = {kind: defaultdict(list) for kind in ("read", "manager_update", "manager_now")}
    for kind in by_cycle:
        for row in by_kind[kind]:
            by_cycle[kind][row[4]].append(row)

    def window(kind, start, end):
        series = by_kind[kind]
        return series[bisect_left(series, start, key=lambda r: r[1]):
                      bisect_right(series, end, key=lambda r: r[1])]

    runs = []
    # The interval ends at the first advancing controller update, if recorded.
    controller = by_kind["arm_update"]
    a = 0
    for i in range(1, len(controller) + 1):
        if i < len(controller) and controller[i][5] == controller[a][5]:
            continue
        previous = controller[a:i]
        first, last = previous[0], previous[-1]
        stop = controller[i][1] if i < len(controller) else last[1]
        if len(previous) >= 2 and stop - first[1] > 100_000_000:
            runs.append((previous, stop))
        a = i

    events = []
    for run, stop in sorted(runs, key=lambda item: item[1] - item[0][0][1], reverse=True):
        first, last = run[0], run[-1]
        start = first[1]
        reads = [row for point in run for row in by_cycle["read"][point[4]]]
        manager = [row for point in run for row in by_cycle["manager_update"][point[4]]]
        clocks = [row for point in run for row in by_cycle["manager_now"][point[4]]]
        applied = window("clock_apply", start, stop)
        taken = window("clock_take", start, stop)
        published = [row for row in window("arm_publish", start, stop) if row[5] == first[5]]
        before = window("clock_apply", max(0, start-5_000_000_000), start)
        after = window("clock_apply", stop, stop+5_000_000_000)
        neighbors = (before[-1:] + applied + after[:1])
        events.append(dict(
            update_stamp_ns=first[5], start_ns=start, last_repeated_ns=last[1], stop_ns=stop,
            repeated_updates=len(run), duration_ms=millis(stop-start),
            controller_period_ns=sorted({row[6] for row in run}),
            read_cycles=len(reads), distinct_sim_inputs=len({row[5] for row in reads}),
            physics_sim_advance_ms=millis(reads[-1][5]-reads[0][5]) if reads else None,
            manager_updates=len(manager), manager_clock_samples=len(clocks),
            distinct_manager_clock_values=sorted({row[5] for row in clocks}),
            manager_clock_applies=len(applied), matched_clock_takes=len(taken),
            clock_apply_interval_ms=max((millis(b[1]-a[1]) for a, b in zip(neighbors, neighbors[1:])), default=None),
            prior_clock_apply=list(before[-1]) if before else None,
            first_following_clock_apply=list((applied or after)[0]) if applied or after else None,
            arm_publications=len(published),
            distinct_position_fingerprints=len({row[6] for row in published}),
            distinct_velocity_fingerprints=len({row[7] for row in published}),
            native_arm=receipt_window(root/"native-early.txt", "arm", start, stop),
            native_clock=receipt_window(root/"native-early.txt", "clock", start, stop),
            production=receipt_window(root/"production-early.txt", "arm", start, stop),
        ))

    sequences = {row[0] for row in rows}
    clock_gaps = sorted(zip(by_kind["clock_apply"], by_kind["clock_apply"][1:]),
                        key=lambda pair: pair[1][1]-pair[0][1], reverse=True)
    apply_report = []
    for first, last in clock_gaps[:12]:
        start, stop = first[1], last[1]
        reads = window("read", start, stop)
        updates = window("arm_update", start, stop)
        apply_report.append(dict(start_ns=start, stop_ns=stop, gap_ms=millis(stop-start),
                                 previous_sim_ns=first[5], next_sim_ns=last[5],
                                 completed_reads=len(reads), arm_updates=len(updates),
                                 native_clock=receipt_window(root/"native-early.txt", "clock", start, stop)))
    compare = defaultdict(int)
    deltas = []
    for arm in controller:
        now_records = by_cycle["manager_now"][arm[4]]
        preceding = [row for row in now_records if row[1] <= arm[1]]
        inputs = by_cycle["manager_update"][arm[4]]
        if preceding:
            compare["internal_clock_sampled"] += 1
            if preceding[-1][5] == arm[5]:
                compare["matches_latest_internal_clock"] += 1
        if inputs:
            compare["physics_time_sampled"] += 1
            deltas.append(arm[5] - inputs[-1][5])
            if inputs[-1][5] == arm[5]:
                compare["matches_physics_time"] += 1
    sorted_rows = sorted(rows, key=lambda row: row[0])
    holes = [dict(after_sequence=a[0], before_sequence=b[0], start_ns=a[1], end_ns=b[1])
             for a, b in zip(sorted_rows, sorted_rows[1:]) if b[0] - a[0] > 1]
    apply_delays = sorted(millis(row[1] - row[6]) for row in by_kind["clock_take"])
    arm_headers = {row[5] for row in controller}
    return dict(counts=counts, sequence_high=max(sequences), missing=max(sequences)+1-len(sequences),
                duplicate_rows=len(rows)-len(sequences), sequence_holes=holes,
                clock_take_to_apply_ms=dict(p50=apply_delays[len(apply_delays)//2],
                                            p99=apply_delays[int(len(apply_delays)*.99)],
                                            maximum=apply_delays[-1]),
                configurations=by_kind["config"],
                clock_qos=by_kind["clock_qos"], arm_update_comparison=compare,
                arm_time_minus_physics_ms=dict(min=millis(min(deltas)), max=millis(max(deltas))),
                arm_publication_headers_seen_at_update=sum(row[5] in arm_headers for row in by_kind["arm_publish"]),
                largest_apply_gaps=apply_report, repeated_controller_timestamps=events)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("run", type=Path)
    args = parser.parse_args()
    print(json.dumps(summarize(args.run, read_rows(args.run/"clock-trace.bin")), indent=2))


if __name__ == "__main__":
    main()
