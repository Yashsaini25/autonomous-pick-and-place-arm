"""Record the production Python feedback and clock callbacks without commanding motion."""

import argparse
from pathlib import Path
import signal
import sys
from threading import Event
import time

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.with_name("2026-12-01_batch16")))
sys.path.insert(0, str(HERE.with_name("2026-12-06_workstation")))
from freshness import FeedbackMonitor
from carry_feedback import SimulationClock

STREAMS = {
    "arm": "/arm_controller/controller_state",
    "gripper": "/gripper_controller/controller_state",
    "clock": "/clock",
    "joint_states": "/joint_states",
}


def capture(stream, name, stamp, info):
    mono = time.monotonic_ns()
    realtime = time.time_ns()
    sim = stamp.sec * 1_000_000_000 + stamp.nanosec
    stream.write(f"{name} {sim} {mono} {realtime} "
                 f"{info.get('source_timestamp', 0)} {info.get('received_timestamp', 0)} "
                 f"{info.get('publication_sequence_number') or 0}\n")


class Monitor(FeedbackMonitor):
    def __init__(self, stream, alerts):
        self.trace = stream
        super().__init__(lambda _message: None, lambda: "stationary lifecycle", alerts)

    def arm(self, msg, info):
        capture(self.trace, "arm", msg.header.stamp, info)
        super().arm(msg)

    def grip(self, msg, info):
        capture(self.trace, "gripper", msg.header.stamp, info)
        super().grip(msg)

    def joints(self, msg, info):
        capture(self.trace, "joint_states", msg.header.stamp, info)
        super().joints(msg)


class Clock(SimulationClock):
    def __init__(self, node, stream):
        self.trace = stream
        super().__init__(node)

    def receive(self, msg, info):
        capture(self.trace, "clock", msg.clock, info)
        super().receive(msg)


def main():
    import rclpy

    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("output", type=Path)
    parser.add_argument("seconds", type=int, choices=range(1, 901), metavar="SECONDS")
    args = parser.parse_args()
    stop = Event()
    with args.output.open("x") as stream, args.output.with_suffix(".events").open("x", buffering=1) as events:
        stream.write("stream sim_ns callback_mono_ns callback_realtime_ns dds_source_ns dds_receive_ns publication_sequence\n")
        events.write("monotonic_ns event arm gripper clock joints\n")
        events.write(f"{time.monotonic_ns()} initialize 0 0 0 0\n")
        rclpy.init(args=[])
        monitor = None
        try:
            for sig in (signal.SIGINT, signal.SIGTERM):
                signal.signal(sig, lambda *_: stop.set())
            monitor = Monitor(stream, args.output.with_suffix(".alerts.jsonl"))
            clock = Clock(monitor.node, stream)
            events.write(f"{time.monotonic_ns()} registered 0 0 0 0\n")
            counts = (0, 0, 0, 0)
            deadline = time.monotonic() + args.seconds
            clock_error_recorded = False
            while not stop.wait(.02) and time.monotonic() < deadline:
                current = tuple(monitor.node.count_publishers(topic) for topic in STREAMS.values())
                if current != counts:
                    events.write(f"{time.monotonic_ns()} graph " + " ".join(map(str, current)) + "\n")
                    counts = current
                if clock.error and not clock_error_recorded:
                    events.write(f"{time.monotonic_ns()} clock_regressed 0 0 0 0\n")
                    clock_error_recorded = True
        finally:
            if monitor is not None:
                monitor.close()
            rclpy.try_shutdown()
            events.write(f"{time.monotonic_ns()} stopped 0 0 0 0\n")


if __name__ == "__main__":
    main()
