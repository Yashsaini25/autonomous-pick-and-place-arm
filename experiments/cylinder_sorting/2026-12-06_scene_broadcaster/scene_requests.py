"""Issue bounded, read-only scene/info requests for a stationary comparison."""

import argparse
import json
import os
from pathlib import Path
import subprocess
import sys
import time


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--count", type=int, default=6)
    parser.add_argument("--spacing", type=float, default=10)
    parser.add_argument("--client", choices=("persistent", "fresh"), default="persistent")
    args = parser.parse_args()
    if not 1 <= args.count <= 20 or not 1 <= args.spacing <= 120:
        parser.error("count must be 1–20 and spacing must be 1–120 seconds")

    if args.client == "persistent":
        from gz.transport import Node
        from gz.msgs.empty_pb2 import Empty
        from gz.msgs.scene_pb2 import Scene

        node = Node()

    schedule = time.monotonic()
    for index in range(args.count):
        time.sleep(max(0, schedule - time.monotonic()))
        schedule = time.monotonic() + args.spacing
        if args.client == "fresh":
            result = subprocess.run(
                [sys.executable, str(Path(__file__).resolve()), "--count", "1"],
                check=False, timeout=12,
            )
            if result.returncode:
                return result.returncode
            continue

        start = time.monotonic_ns()
        ok, reply = node.request("/world/empty/scene/info", Empty(), Empty, Scene, 4000)
        print(json.dumps({
            "pid": os.getpid(),
            "start_ns": start, "stop_ns": time.monotonic_ns(),
            "ok": ok, "models": len(reply.model) if ok else None,
        }), flush=True)
        if not ok:
            return 1
    return 0


if __name__ == "__main__":
    sys.exit(main())
