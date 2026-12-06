"""Analyze complete DDS receiver lifetimes, including discovery and first delivery."""

import argparse
from collections import defaultdict
import json
from pathlib import Path
import sys

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.with_name("2026-12-06_workstation")))
import analyze_progression as phases

NS_MS = 1e6
STREAMS = ("arm", "gripper", "clock", "joint_states")


def events(path):
    rows = path.read_text().splitlines()[1:]
    result = []
    for line in rows:
        stamp, name, *counts = line.split()
        result.append((int(stamp), name, dict(zip(STREAMS, map(int, counts), strict=True))))
    return result


def read(path):
    by_stream = defaultdict(list)
    with path.open() as source:
        next(source)
        for line in source:
            fields = line.split()
            if len(fields) != 7:
                raise ValueError(f"Incomplete row in {path}: {line}")
            by_stream[fields[0]].append(tuple(map(int, fields[1:])))
    return by_stream


def gap(a, b):
    return dict(gap_ms=(b[1] - a[1]) / NS_MS, first_mono_ns=a[1], second_mono_ns=b[1],
                sim_advance_ms=(b[0] - a[0]) / NS_MS, first_sequence=a[-1], second_sequence=b[-1],
                second_source_to_receive_ms=(b[4] - b[3]) / NS_MS if 0 < b[3] <= b[4] else None)


def summarize(rows, init, registered, discovered, boundaries):
    if not rows:
        return {"observations": 0, "registered_ns": registered, "discovered_ns": discovered}
    progress = [rows[0]]
    for row in rows[1:]:
        if row[0] > progress[-1][0]:
            progress.append(row)
    result = dict(
        observations=len(rows), advancing=len(progress),
        backward_clock_or_state_stamps=sum(b[0] < a[0] for a, b in zip(rows, rows[1:])),
        whole_sequence_skips=sum(max(0, b[-1] - a[-1] - 1) for a, b in zip(rows, rows[1:])
                                 if a[-1] > 0 and b[-1] > a[-1]),
        sequence_regressions=sum(0 < b[-1] < a[-1] for a, b in zip(rows, rows[1:])),
        first_callback_ns=rows[0][1], discovery_ns=discovered,
        init_to_first_ms=(rows[0][1] - init) / NS_MS,
        registered_to_first_ms=(rows[0][1] - registered) / NS_MS,
        discovery_to_first_ms=(rows[0][1] - discovered) / NS_MS if discovered else None,
    )
    position = {row[1]: index for index, row in enumerate(rows)}
    progress_gaps = []
    for a, b in zip(progress, progress[1:]):
        entry = gap(a, b)
        if entry["gap_ms"] > 100:
            segment = rows[position[a[1]]:position[b[1]]+1]
            entry["received_callbacks_including_endpoints"] = len(segment)
            entry["distinct_sim_stamps"] = len({row[0] for row in segment})
            entry["max_raw_callback_gap_ms"] = max(
                (right[1]-left[1])/NS_MS for left, right in zip(segment, segment[1:]))
        progress_gaps.append(entry)
    intervals = {"all": (0, 2**63 - 1), **boundaries}
    reports = {}
    for name, (start, end) in intervals.items():
        mask = [row for row in progress if start <= row[1] < end]
        # A gap crossing a window boundary stays visible in both the complete
        # report and the interval touched by its destination sample.
        gaps = [entry for entry in progress_gaps if start <= entry["second_mono_ns"] < end]
        if not mask:
            continue
        reports[name] = dict(
            callbacks=len(mask),
            source_to_receive_ms=phases.percentiles((r[4]-r[3])/NS_MS for r in mask if 0 < r[3] <= r[4] <= r[2]),
            receive_to_callback_ms=phases.percentiles((r[2]-r[4])/NS_MS for r in mask if 0 < r[4] <= r[2]),
            advancing_gap_ms=phases.percentiles(g["gap_ms"] for g in gaps),
            gaps_over_100ms=[g for g in gaps if g["gap_ms"] > 100],
        )
    result["intervals"] = reports
    return result


def receiver(data, event_path, boundaries):
    timeline = events(event_path)
    initial = next(stamp for stamp, description, _ in timeline if description == "initialize")
    registered = next(stamp for stamp, description, _ in timeline if description == "registered")
    samples = read(data)
    return {name: summarize(samples[name], initial, registered,
                            next((s for s, event, counts in timeline
                                  if event in ("matched", "graph") and counts[name]), None),
                            boundaries)
            for name in STREAMS}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("run", type=Path)
    args = parser.parse_args()
    root = args.run
    timeline = {}
    for name in ("timeline.txt", "late-control-timeline.txt"):
        path = root / name
        if path.exists():
            timeline.update({label: int(stamp) for stamp, label in
                             (line.split() for line in path.read_text().splitlines())})
    for line in (root / "planning.log").read_text().splitlines():
        if line.startswith('{"plan":'):
            item = json.loads(line)
            if "start_ns" in item:
                timeline[f'plan_{item["plan"]}_start'] = item["start_ns"]
            if "stop_ns" in item:
                timeline[f'plan_{item["plan"]}_done'] = item["stop_ns"]
    boundaries = {}
    for name, first, last in (
        ("simulator_startup", "simulator_start", "guard_ready"),
        ("integrated_setup", "stage_start", "stage_done"),
        ("continuous_planning", "stage_done", "planning_done"),
        ("first_complete_plan_set", "plan_1_start", "plan_1_done"),
        ("late_receiver_control", "late_readers_start", "late_readers_done"),
    ):
        if first in timeline and last in timeline:
            boundaries[name] = (timeline[first], timeline[last])
    report = dict(timeline_ns=timeline, intervals=boundaries)
    for name in ("native-early", "production-early", "native-late", "production-late"):
        data = root / f"{name}.txt"
        if data.exists() and data.stat().st_size:
            event_name = f"{name}.txt.events" if name.startswith("native") else f"{name}.events"
            report[name] = receiver(data, root / event_name, boundaries)
    capture = root / "phases.bin"
    if capture.exists() and capture.stat().st_size:
        with capture.open("rb") as data:
            report["physics"] = phases.analyze(list(phases.samples(data)))
        with (root / "phases.poses.txt").open() as stream:
            report["observer"] = phases.summarize_observer(stream)
    with (root / "guest-clock.txt").open() as stream:
        header = next(stream)
        complete = [header]
        mono_column = header.split().index("mono_ns")
        dropped_tail = 0
        capture_stop = timeline.get("capture_stop_requested", 2**63-1)
        for line in stream:
            if not line.endswith("\n"):
                dropped_tail += 1
                continue
            if int(line.split()[mono_column]) <= capture_stop:
                complete.append(line)
        report["guest_heartbeat"] = phases.summarize_guest_clock(iter(complete))
        report["guest_heartbeat"]["partial_tail_rows"] = dropped_tail
    with (root / "scheduler.jsonl").open() as stream:
        header = json.loads(next(stream))
        records = [row for row in map(json.loads, stream) if "wall_s" in row]
    report["resources"] = phases.summarize_resources(records, header["ticks_per_second"])
    print(json.dumps(report, indent=2))


if __name__ == "__main__":
    main()
