"""Read-only, stationary comparison of full and isolated Gazebo pose delivery."""

import argparse
from collections import deque
import ctypes
import json
from pathlib import Path
from threading import Lock
import time

from gz.msgs.pose_v_pb2 import Pose_V
from gz.transport import Node

from station import init_ros, pilot, verify_runtime, w
from carry_feedback import Alignment, Arm, CarryFeedbackError, DYNAMIC_TOPIC, PoseFeed, SimulationClock


def probe(layout, output, seconds):
    objects = json.loads(layout.read_text())['objects']
    identity = next(item['name'] for item in objects if item['cylinder'])
    legacy, local_dynamic, isolated, arm = [], [], {}, deque(maxlen=128)
    lock = Lock()
    gz = Node()

    def listener(rows):
        def record(message):
            received = time.monotonic()
            pose = next((item for item in message.pose if item.name==identity), None)
            if pose is not None:
                stamp=message.header.stamp
                rows.append(dict(sim_s=stamp.sec+stamp.nsec*1e-9, wall_s=received,
                                 entities=len(message.pose), bytes=message.ByteSize()))
        return record

    def joints(message):
        values = dict(zip(message.joint_names, message.feedback.positions))
        if set(values)==set(w.p.ARM):
            stamp = message.header.stamp
            with lock:
                arm.append(Arm(stamp.sec+stamp.nanosec*1e-9,time.monotonic(),
                               tuple(values[name] for name in w.p.ARM)))

    init_ros()
    node = w.PlanNode()
    monitor = None
    began = ended = rejected = failure = None
    before, after = Alignment(), Alignment()
    try:
        guard = verify_runtime(node)
        monitor = pilot.FeedbackMonitor(joints,lambda:'stationary carry transport test',
                                        output.with_suffix('.feedback.jsonl'))
        clock = SimulationClock(monitor.node)
        monitor.wait_initial()
        w.require(all(pilot.finite_slow(monitor.snapshot().get(key)) for key in
                      ('joint_velocity','measured_velocity','command_velocity')),
                  'Carry instrumentation requires an independently stationary arm')
        w.require(gz.subscribe(Pose_V,'/world/empty/pose/info',listener(legacy)) and
                  gz.subscribe(Pose_V,DYNAMIC_TOPIC,listener(local_dynamic)),
                  'Stationary probe could not subscribe')
        with PoseFeed(identity) as feed:
            time.sleep(.4)
            expected = feed.snapshot()[-1].xyz

            def collect(duration, alignment):
                limit = time.monotonic()+duration
                while time.monotonic() < limit:
                    poses = feed.snapshot()
                    isolated.update({p.sequence: vars(p) for p in poses})
                    with lock:
                        history = tuple(arm)
                    clock_sample = clock.sample()
                    alignment.check(history,poses,time.monotonic(),lambda _: expected,clock=clock_sample)
                    guard.check()
                    time.sleep(.02)

            collect(seconds,before)
            began=time.monotonic()
            # PyDLL holds only this process's interpreter lock. Gazebo,
            # its physics clock, and the isolated pose process keep running.
            ctypes.PyDLL(None).usleep(350000)
            ended=time.monotonic()
            try:
                collect(.01,before)
            except CarryFeedbackError as error:
                rejected=str(error)
            time.sleep(.25)
            collect(seconds,after)
            w.require(rejected, 'Forced monitoring stall did not fail the freshness test')
    except BaseException as error:
        failure = str(error)
        raise
    finally:
        pilot.atomic(output,dict(identity=identity,delay_started_s=began,delay_ended_s=ended,
                     rejection=rejected,error=failure,legacy=legacy,local_dynamic=local_dynamic,
                     isolated=list(isolated.values()),normal_before=list(before.rows),
                     normal_after=list(after.rows)))
        gz.unsubscribe('/world/empty/pose/info')
        gz.unsubscribe(DYNAMIC_TOPIC)
        if monitor is not None:
            monitor.close()
        node.destroy_node()
        w.rclpy.shutdown()


if __name__ == '__main__':
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('layout',type=Path)
    parser.add_argument('output',type=Path)
    parser.add_argument('--seconds',type=float,default=4.)
    args=parser.parse_args()
    if not 1. <= args.seconds <= 10.:
        parser.error('--seconds must be between 1 and 10')
    probe(args.layout,args.output,args.seconds)
