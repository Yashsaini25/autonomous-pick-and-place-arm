"""Buffer bounded controller-clock probe packets without touching the simulator."""

import argparse
from pathlib import Path
import signal
import socket
import time


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("socket", type=Path)
    parser.add_argument("trace", type=Path)
    args = parser.parse_args()
    stopping = False

    def stop(_signal, _frame):
        nonlocal stopping
        stopping = True

    signal.signal(signal.SIGTERM, stop)
    signal.signal(signal.SIGINT, stop)
    with args.trace.open("xb") as trace, socket.socket(socket.AF_UNIX, socket.SOCK_DGRAM) as source:
        source.bind(str(args.socket))
        deadline = time.monotonic() + 650
        source.settimeout(.2)
        try:
            while not stopping and time.monotonic() < deadline:
                try:
                    packet = source.recv(2048)
                except TimeoutError:
                    continue
                if len(packet) != 1280:
                    raise ValueError("Unexpected clock trace packet size")
                trace.write(packet)
        finally:
            args.socket.unlink()


if __name__ == "__main__":
    main()
