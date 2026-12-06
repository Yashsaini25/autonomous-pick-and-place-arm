"""Keep the guarded phase, observer and scheduler collectors open for one lifecycle."""

import argparse
from pathlib import Path
from threading import Thread

import sys

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.with_name("2026-12-06_workstation")))
sys.path.insert(0, str(HERE.with_name("2026-12-03_batch18b")))
from capture_progression import capture
from guard_client import attach_active
from sample_scheduler import sample


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("manifest", type=Path)
    parser.add_argument("scope", type=Path)
    parser.add_argument("output", type=Path)
    parser.add_argument("seconds", type=int, choices=range(1, 901), metavar="SECONDS")
    parser.add_argument("--without-wait-trace", action="store_true",
                        help="Capture with the stock server and no wait-profiler preload")
    args = parser.parse_args()
    pids = {fields[0]: int(fields[1])
            for line in args.manifest.read_text().splitlines()
            if (fields := line.split())}
    scheduler = Thread(target=sample, args=(pids["gazebo-server"], args.output / "scheduler.jsonl",
                                           args.seconds, pids), daemon=True)
    guard = attach_active(HERE.parents[2], "provisional_actuators")
    scheduler.start()
    wait_socket = None if args.without_wait_trace else args.scope / "wait.sock"
    capture(args.scope / "phase.sock", args.output / "phases.bin", args.seconds, guard,
            args.scope / "poses.sock", wait_socket)
    scheduler.join()


if __name__ == "__main__":
    main()
