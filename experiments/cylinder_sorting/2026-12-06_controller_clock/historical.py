"""Correlate the previously recorded DDS delivery and guest samples independently."""

import argparse
import json
from pathlib import Path
import sys

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.with_name("2026-12-06_subscriber_lifecycle")))
from analyze import read as read_dds
sys.path.insert(0, str(HERE.with_name("2026-12-06_workstation")))
from analyze_progression import samples


def run(root, report):
    late = read_dds(root/"production-late.txt")["arm"]
    worst = max(late, key=lambda row: row[4]-row[3])
    publication = worst[0], worst[3], worst[5]
    pairs = {}
    for peer in ("native-early", "production-early", "native-late", "production-late"):
        same = next((row for row in read_dds(root/f"{peer}.txt")["arm"]
                     if (row[0], row[3], row[5]) == publication), None)
        if same:
            pairs[peer] = dict(dds_source_to_receive_ms=(same[4]-same[3])/1e6,
                               receive_to_callback_ms=(same[2]-same[4])/1e6,
                               callback_wall_ns=same[1])
    guest = report["guest_heartbeat"]["worst"][0]
    guest_end = guest["ending_monotonic_s"]
    guest_begin = guest_end - guest["wall_ms"]/1000
    intervals = []
    previous = None
    with (root/"phases.bin").open("rb") as trace:
        for row in samples(trace):
            wall = row["post_ns"]/1e9
            if previous is not None and guest_begin <= wall <= guest_end:
                intervals.append(wall-previous)
            previous = wall
    return dict(
        publication=dict(sim_ns=publication[0], dds_source_ns=publication[1], sequence=publication[2]),
        peers=pairs, guest_heartbeat=guest, physics_steps_during_heartbeat_gap=len(intervals),
        max_physics_step_during_heartbeat_gap_ms=max(intervals, default=0)*1000,
    )


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("run", type=Path)
    parser.add_argument("summary", type=Path)
    args = parser.parse_args()
    print(json.dumps(run(args.run, json.loads(args.summary.read_text())), indent=2))
