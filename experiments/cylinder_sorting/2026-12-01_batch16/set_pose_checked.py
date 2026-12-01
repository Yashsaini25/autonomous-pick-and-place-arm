"""Set a cylinder pose and record reply latency and independent readback."""
import json
import math
from pathlib import Path
import threading
import time

from gz.msgs.pose_pb2 import Pose
from gz.msgs.pose_v_pb2 import Pose_V
from gz.msgs.boolean_pb2 import Boolean
from gz.transport import Node

LOG = Path(__file__).with_name('set_pose_events.jsonl')
WORLD = '/world/empty'

def xyz(p):
    return p.position.x, p.position.y, p.position.z

def apply(gz, name, target, always_poll=False):
    lock = threading.Lock()
    latest = [None, 0.]
    def callback(message):
        for pose in message.pose:
            if pose.name == name:
                with lock:
                    latest[:] = [tuple(xyz(pose)), time.monotonic()]
    reader = Node()
    if not reader.subscribe(Pose_V, f'{WORLD}/pose/info', callback):
        raise RuntimeError('Cannot subscribe to independent Gazebo pose readback.')
    start = time.monotonic()
    event = {'name':name, 'target_xyz_m':list(target)}
    try:
        request = Pose(name=name)
        request.position.x, request.position.y, request.position.z = target
        request.orientation.w = 1.
        ok, reply = gz.request(f'{WORLD}/set_pose', request, Pose, Boolean, 5000)
        response_time = time.monotonic()
        confirmed = bool(ok and reply.data)
        event.update(confirmed=confirmed, reply_latency_s=response_time-start)
        if not confirmed or always_poll:
            deadline = response_time + 20.
            while True:
                with lock:
                    position, timestamp = latest
                if position is not None and timestamp >= response_time and math.dist(position, target) <= .0001:
                    event.update(readback_xyz_m=position, poll_delay_s=time.monotonic()-response_time,
                                 readback_error_mm=1000*math.dist(position,target), matched=True)
                    break
                if time.monotonic() >= deadline:
                    event.update(readback_xyz_m=position, poll_delay_s=time.monotonic()-response_time,
                                 matched=False)
                    raise RuntimeError('Independent Gazebo readback did not match set_pose target within 0.1 mm in 20 s.')
                time.sleep(min(.5, max(0., deadline-time.monotonic())))
        return event
    finally:
        event.setdefault('confirmed', False)
        event.setdefault('reply_latency_s', time.monotonic()-start)
        with LOG.open('a') as stream:
            stream.write(json.dumps(event)+'\n')
        print('set_pose event:', json.dumps(event), flush=True)
        reader.unsubscribe(f'{WORLD}/pose/info')
