"""Summarize the matched stationary windows and join their owner traces."""

import argparse
import json
from pathlib import Path
import sys

from analyze_spans import integrity, read, summarize

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.with_name("2026-12-06_workstation")))
sys.path.insert(0, str(HERE.with_name("2026-12-06_workstation_memory_5gb")))
import analyze_progression as progression
import analyze_workers


def summarize_window(folder):
    capture = json.loads((folder / "phases.record.json").read_text())
    if capture["error"]:
        raise RuntimeError(f"{folder.name}: {capture['error']}")
    with (folder / "scheduler.jsonl").open() as stream:
        header = json.loads(next(stream))
        scheduler = [row for row in map(json.loads, stream) if "wall_s" in row]
    with (folder / "phases.bin").open("rb") as stream:
        phase_rows = list(progression.samples(stream))
    result = progression.analyze(phase_rows, scheduler)
    with (folder / "phases.poses.txt").open() as stream:
        result["observer"] = progression.summarize_observer(stream)
    with (folder / "guest-clock.txt").open() as stream:
        result["guest_clock"] = progression.summarize_guest_clock(stream)
    with (folder / "ros.txt").open() as stream:
        result["native_ros"] = progression.summarize_ros(stream, ())
    # Describe receiver startup separately while retaining the full-window result.
    cutoff_ns = int(capture["start_monotonic_s"] * 1e9) + 3_000_000_000
    with (folder / "ros.txt").open() as stream:
        header_line = next(stream)
        warmed = [header_line]
        for line in stream:
            fields = line.split(maxsplit=3)
            if len(fields) >= 3 and int(fields[2]) >= cutoff_ns:
                warmed.append(line)
    result["native_ros_after_3_seconds"] = progression.summarize_ros(iter(warmed), ())
    with (folder / "phases.waits.txt").open() as stream:
        worker_records = stream.readlines()
    result["workers"] = analyze_workers.summarize(worker_records)
    sampled_callbacks = [
        worker
        for line in worker_records
        if (row := analyze_workers.report(line))["kind"] == "postupdate_coverage"
        for worker in row["workers"]
        if worker["callback"].endswith("::SceneBroadcaster")
    ]
    result["scene_callback_samples"] = dict(
        samples=len(sampled_callbacks),
        wall_ms=progression.percentiles(worker["callback_wall_ms"] for worker in sampled_callbacks),
        cpu_ms=progression.percentiles(worker["callback_cpu_ms"] for worker in sampled_callbacks),
    )
    result["resources"] = progression.summarize_resources(scheduler, header["ticks_per_second"])
    return result, phase_rows[0]["pre_ns"], phase_rows[-1]["post_ns"], {
        row["iteration"] for row in phase_rows if row["iteration"] % 1024 == 0
    }


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("run", type=Path)
    parser.add_argument("report", type=Path)
    args = parser.parse_args()
    root = args.run
    owner_file, scene_file = root / "owner-spans.txt", root / "scene-spans.txt"
    owner, scene = (read(owner_file), read(scene_file)) if owner_file.exists() else ([], [])
    args.report.mkdir(exist_ok=True)
    for folder in sorted(root.iterdir()):
        if not (folder / "phases.record.json").exists():
            continue
        result, start, end, expected = summarize_window(folder)
        if scene:
            result["span_integrity"] = {"scene": integrity(scene), "owner": integrity(owner)}
            result["spans"] = summarize(scene, owner, start, end)
            received = {span.iteration for span in scene if span.operation == "post_update"
                        and start <= span.start_ns <= end}
            result["span_coverage"] = dict(expected=len(expected), received=len(expected & received),
                                           missed=sorted(expected - received))
        (args.report / f"{folder.name}.json").write_text(json.dumps(result, indent=2) + "\n")


if __name__ == "__main__":
    main()
