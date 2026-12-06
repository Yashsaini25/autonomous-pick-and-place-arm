"""Collect Gazebo phase timing without a ROS executor or motion client."""

import argparse
from contextlib import ExitStack
import json
from pathlib import Path
import selectors
import socket
import struct
import sys
import time

BATCH = 10
STEP = struct.Struct('=8Q')
RECEIPT = struct.Struct('=Q')
PACKET_SIZE = BATCH*STEP.size


def capture(path, output, seconds, guard, pose_socket=None, wait_socket=None):
    start = time.monotonic()
    rows = 0
    error = None
    try:
        with ExitStack() as stack:
            reader = stack.enter_context(selectors.DefaultSelector())
            sidecars = {endpoint:stack.enter_context(output.with_suffix(suffix).open('xb'))
                        for endpoint,suffix in ((pose_socket,'.poses.txt'),(wait_socket,'.waits.txt'))
                        if endpoint is not None}
            for endpoint in (path,*sidecars):
                receipt = stack.enter_context(socket.socket(socket.AF_UNIX,socket.SOCK_DGRAM))
                receipt.bind(str(endpoint))
                stack.callback(endpoint.unlink)
                receipt.setblocking(False)
                reader.register(receipt,selectors.EVENT_READ,data=endpoint)
            stream = stack.enter_context(output.open('xb'))
            next_guard = start
            while time.monotonic()-start<seconds:
                now = time.monotonic()
                if now>=next_guard:
                    guard.check()
                    next_guard = now+.2
                for event,_ in reader.select(.05):
                    phase = event.data==path
                    packet,_,flags,_ = event.fileobj.recvmsg(PACKET_SIZE if phase else 8192)
                    received = time.monotonic_ns()
                    if flags & socket.MSG_TRUNC or (phase and len(packet)!=PACKET_SIZE):
                        raise ValueError('Incomplete Gazebo diagnostic packet')
                    if phase:
                        stream.write(RECEIPT.pack(received))
                        stream.write(packet)
                        rows += BATCH
                    else:
                        sidecars[event.data].write(str(received).encode()+b' '+packet+b'\n')
        guard.check()
        if rows==0:
            raise RuntimeError('No Gazebo phase timing frames were received')
    except Exception as exc:
        error = str(exc)
        raise
    finally:
        report = dict(samples=rows,error=error,start_monotonic_s=start,
                      elapsed_s=time.monotonic()-start,guard_session=guard.path.name)
        output.with_suffix('.record.json').write_text(json.dumps(report,indent=2)+'\n')


if __name__=='__main__':
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument('socket',type=Path)
    cli.add_argument('output',type=Path)
    cli.add_argument('--seconds',type=int,default=120)
    cli.add_argument('--pose-socket',type=Path,help='Measure overhead of the simultaneous physics state observer')
    cli.add_argument('--wait-socket',type=Path,help='Capture long server condition waits')
    args = cli.parse_args()
    if not 1<=args.seconds<=180:
        cli.error('--seconds must be between 1 and 180')
    directory=Path(__file__).resolve().parent
    sys.path.insert(0,str(directory.parent/'2026-12-03_batch18b'))
    from guard_client import attach_active
    capture(args.socket,args.output,args.seconds,attach_active(directory.parents[2],'provisional_actuators'),
            pose_socket=args.pose_socket,wait_socket=args.wait_socket)
