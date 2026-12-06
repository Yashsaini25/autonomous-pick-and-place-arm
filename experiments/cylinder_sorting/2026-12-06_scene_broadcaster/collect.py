"""Capture bounded SceneBroadcaster spans from a local Unix datagram socket."""

import argparse
from pathlib import Path
import signal
import socket
import time


def stop_collection(_signal, _frame):
    raise KeyboardInterrupt


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("socket", type=Path)
    parser.add_argument("output", type=Path)
    parser.add_argument("--seconds", type=int, default=180)
    args = parser.parse_args()
    if not 1 <= args.seconds <= 1800:
        parser.error("--seconds must be between 1 and 1800")

    signal.signal(signal.SIGTERM, stop_collection)
    address = args.socket.resolve()
    with args.output.open("xb", buffering=0) as output, socket.socket(socket.AF_UNIX, socket.SOCK_DGRAM) as listener:
        listener.bind(str(address))
        try:
            deadline = time.monotonic() + args.seconds
            for _ in range(4096):
                remaining = deadline - time.monotonic()
                if remaining <= 0:
                    break
                listener.settimeout(remaining)
                try:
                    packet = listener.recv(256)
                except TimeoutError:
                    break
                output.write(packet)
        except KeyboardInterrupt:
            pass
        finally:
            address.unlink()


if __name__ == "__main__":
    main()
