"""Join SceneBroadcaster, user-space transport owner, and service request timestamps."""

import argparse
from collections import Counter
from dataclasses import dataclass
import json
from pathlib import Path


@dataclass(frozen=True)
class Span:
    sequence: int
    pid: int
    tid: int
    iteration: int
    start_ns: int
    stop_ns: int
    cpu_ns: int
    lock: str
    operation: str

    @property
    def ms(self):
        return (self.stop_ns - self.start_ns) / 1e6


def read(path):
    records = []
    with path.open() as source:
        for line in source:
            kind, *values, address, operation = line.split()
            record = Span(*map(int, values), address, operation)
            if kind != "scene" or not 0 < record.start_ns <= record.stop_ns:
                raise ValueError(f"Invalid trace record in {path}: {line}")
            records.append(record)
    return records


def overlapping(a, b):
    return max(0, min(a.stop_ns, b.stop_ns) - max(a.start_ns, b.start_ns))


def integrity(rows):
    sequences = {row.sequence for row in rows}
    return dict(rows=len(rows), last_sequence=max(sequences, default=-1),
                duplicates=len(rows) - len(sequences),
                missing=(max(sequences) + 1 - len(sequences)) if sequences else 0)


def summarize(scene, transport, start, end):
    scene = [span for span in scene if start <= span.start_ns < end]
    transport = [span for span in transport if start <= span.start_ns < end]
    callbacks = [span for span in scene if span.operation == "post_update"]
    owners = [span for span in transport if span.operation == "transport_reply_sleep"]
    locks = [span for span in transport if span.operation == "transport_connection_lock"]
    joins = []
    for wait in locks:
        owner = max((span for span in owners if span.pid == wait.pid and span.lock == wait.lock
                     and span.tid != wait.tid and overlapping(wait, span)),
                    key=lambda span: overlapping(wait, span), default=None)
        spans = [span for span in scene if span.tid == wait.tid and span.pid == wait.pid
                 and span.start_ns <= wait.start_ns < wait.stop_ns <= span.stop_ns]
        operations = [s.operation for s in sorted(spans, key=lambda span: span.ms)]
        post = next((s for s in spans if s.operation == "post_update"), None)
        joins.append(dict(wait_tid=wait.tid, owner_tid=owner.tid if owner else None,
                          lock=wait.lock, wait_start_ns=wait.start_ns, wait_stop_ns=wait.stop_ns,
                          wait_ms=wait.ms, wait_cpu_ms=wait.cpu_ns / 1e6,
                          sleep_start_ns=owner.start_ns if owner else None,
                          sleep_stop_ns=owner.stop_ns if owner else None,
                          overlap_ms=overlapping(wait, owner) / 1e6 if owner else 0,
                          operations=operations, iteration=post.iteration if post else None))
    return dict(operations=Counter(span.operation for span in scene),
                longest_ms={operation: max(span.ms for span in scene if span.operation == operation)
                            for operation in {span.operation for span in scene}},
                post_samples=sum(s.iteration % 1024 == 0 for s in callbacks),
                slow_callbacks=sum(s.ms >= 5 for s in callbacks),
                callbacks_over_100ms=sum(s.ms > 100 for s in callbacks),
                owner_sleeps=len(owners), waits=len(locks),
                same_lock_pairs=sum(row["overlap_ms"] > 0 for row in joins), joins=joins)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("scene", type=Path)
    parser.add_argument("owner", type=Path)
    parser.add_argument("--start-ns", type=int, default=0)
    parser.add_argument("--end-ns", type=int, default=2**63 - 1)
    args = parser.parse_args()
    scene, owner = read(args.scene), read(args.owner)
    print(json.dumps(dict(scene_integrity=integrity(scene), owner_integrity=integrity(owner),
                          results=summarize(scene, owner, args.start_ns, args.end_ns)), indent=2))


if __name__ == "__main__":
    main()
