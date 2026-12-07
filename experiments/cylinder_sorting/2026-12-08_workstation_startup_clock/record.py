"""Passive Gazebo startup recorders. Neither recorder sends a service request."""

import argparse
import json
from pathlib import Path
import signal
import socket
import sys
from threading import Lock
import time

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.with_name('2026-12-06_workstation')))
from capture_progression import BATCH, PACKET_SIZE, RECEIPT

TOPIC = '/clock'


def ready(path):
    with path.open('x', encoding='utf-8') as stream:
        stream.write(f'{time.monotonic_ns()}\n')


def record_datagrams(output, ready_path, endpoint, done, *, phase_packets):
    rows = 0
    size = PACKET_SIZE if phase_packets else 8192
    try:
        with output.open('xb', buffering=0) as stream, socket.socket(socket.AF_UNIX, socket.SOCK_DGRAM) as listener:
            listener.bind(str(endpoint))
            listener.settimeout(.15)
            ready(ready_path)
            while not done():
                try:
                    packet, _, flags, _ = listener.recvmsg(size)
                except TimeoutError:
                    continue
                received = time.monotonic_ns()
                if flags & socket.MSG_TRUNC or (phase_packets and len(packet) != PACKET_SIZE):
                    raise ValueError('Invalid Gazebo recorder datagram')
                if phase_packets:
                    stream.write(RECEIPT.pack(received) + packet)
                    rows += BATCH
                else:
                    stream.write(str(received).encode() + b' ' + packet + b'\n')
                    rows += 1
    finally:
        if ready_path.exists():
            endpoint.unlink(missing_ok=True)
        print(f'{"Physics phase samples" if phase_packets else "PreUpdate packets"}: {rows}', flush=True)


def gazebo_clock(output, ready_path, done):
    from gz.msgs.clock_pb2 import Clock
    from gz.transport import Node

    node = Node()
    gate = Lock()
    closing = False
    samples_recorded = 0
    with output.open('x', encoding='utf-8') as stream:
        def record(msg):
            nonlocal samples_recorded
            received = time.monotonic_ns()
            with gate:
                if closing:
                    return
                row = dict(event='clock', topic=TOPIC, monotonic_ns=received)
                for attr in ('sim', 'real', 'system'):
                    if msg.HasField(attr):
                        stamp = getattr(msg, attr)
                        row[f'{attr}_ns'] = stamp.sec * 1_000_000_000 + stamp.nsec
                stream.write(json.dumps(row, separators=(',', ':')) + '\n')
                samples_recorded += 1

        if node.subscribe(Clock, TOPIC, record) is False:
            raise RuntimeError(f'Could not register Gazebo {TOPIC} subscription')
        ready(ready_path)
        try:
            while not done():
                time.sleep(.05)
        finally:
            with gate:
                closing = True
            node.unsubscribe(TOPIC)
    print(f'Gazebo {TOPIC} samples: {samples_recorded}', flush=True)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('kind', choices=('phases', 'preupdate', 'gazebo-clock'))
    parser.add_argument('output', type=Path)
    parser.add_argument('ready', type=Path)
    parser.add_argument('--socket', type=Path)
    parser.add_argument('--seconds', type=int, default=400)
    args = parser.parse_args()
    if (args.kind != 'gazebo-clock') != (args.socket is not None):
        parser.error('Provide --socket for the phase or PreUpdate recorder')
    if not 1 <= args.seconds <= 600:
        parser.error('--seconds must be between 1 and 600')
    stopped = False

    def stop(_signal, _frame):
        nonlocal stopped
        stopped = True

    signal.signal(signal.SIGTERM, stop)
    signal.signal(signal.SIGINT, stop)
    deadline = time.monotonic() + args.seconds

    def done():
        return stopped or time.monotonic() >= deadline

    if args.kind == 'gazebo-clock':
        gazebo_clock(args.output, args.ready, done)
    else:
        record_datagrams(args.output, args.ready, args.socket, done, phase_packets=args.kind == 'phases')


if __name__ == '__main__':
    main()
