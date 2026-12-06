"""Record timing at independent simulator, transport, ROS and OS boundaries."""

import argparse
from collections import Counter, deque
import json
import os
from pathlib import Path
import selectors
import socket
import subprocess
from threading import Lock, Thread
import time

import station
from pipeline_feedback import binary_path, parse_frame
from probe_pipeline import cpu_ticks

from control_msgs.msg import JointTrajectoryControllerState
from rclpy.executors import SingleThreadedExecutor
from rclpy.qos import QoSProfile, ReliabilityPolicy
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import JointState


def system_sample(pids):
    processes = {}
    for name,pid in pids.items():
        proc = Path(f'/proc/{pid}')
        try:
            status = (proc/'status').read_text()
            runtime,waited,slices = map(int,(proc/'schedstat').read_text().split())
        except FileNotFoundError:
            continue
        memory = {line.split(':')[0]:int(line.split()[1]) for line in status.splitlines()
                  if line.startswith(('VmRSS:','VmHWM:','VmSwap:'))}
        processes[name] = dict(memory, pid=pid, main_runtime_ns=runtime,
                               main_runnable_wait_ns=waited, main_timeslices=slices)
    return dict(source='system', received_s=time.monotonic(), ticks=cpu_ticks(pids),
                clock_ticks_per_s=os.sysconf('SC_CLK_TCK'), processes=processes,
                cpu_pressure=Path('/proc/pressure/cpu').read_text().splitlines(),
                mem_available_kib=next(int(line.split()[1])
                                      for line in Path('/proc/meminfo').read_text().splitlines()
                                      if line.startswith('MemAvailable:')))


def collect(path, output, manifest, seconds, with_ros):
    pids = {name:int(pid) for name,pid,_ in
            (line.split() for line in manifest.read_text().splitlines())}
    queued = deque(maxlen=4096)
    ros_sequence = Counter()
    lock = Lock()
    node = executor = thread = None

    def record(source, stamp, positions=None):
        received = time.monotonic()
        with lock:
            ros_sequence[source] += 1
            queued.append(dict(source=source,sequence=ros_sequence[source],received_s=received,
                               sim_ns=stamp.sec*1000000000+stamp.nanosec,positions=positions))

    if with_ros:
        station.init_ros()
        node = station.w.rclpy.create_node('workstation_passive_source_timing')
        qos = QoSProfile(depth=8,reliability=ReliabilityPolicy.BEST_EFFORT)
        node.create_subscription(Clock,'/clock',lambda msg: record('clock',msg.clock),qos)
        node.create_subscription(JointState,'/joint_states',
                                 lambda msg: record('joint_states',msg.header.stamp,
                                                    dict(zip(msg.name,msg.position))),qos)
        for name in ('arm','gripper'):
            def callback(msg, name=name):
                record(name,msg.header.stamp,dict(zip(msg.joint_names,msg.feedback.positions)))
            node.create_subscription(JointTrajectoryControllerState,f'/{name}_controller/controller_state',
                                     callback,qos)
        executor = SingleThreadedExecutor()
        executor.add_node(node)
        thread = Thread(target=executor.spin,daemon=True)
        thread.start()

    receiver = socket.socket(socket.AF_UNIX,socket.SOCK_DGRAM)
    native = None
    bound = False
    def write(stream, row):
        stream.write(json.dumps(row,separators=(',',':'),allow_nan=False)+'\n')

    def packet(stream, raw, arrival):
        try:
            frame = parse_frame(raw.decode(),arrival)
        except (ValueError,UnicodeError) as error:
            write(stream,dict(source='parse_error',received_s=arrival,error=str(error)))
            return
        row = frame.timing()
        if frame.source==3:
            row['models'] = {name:[pose.id,*station.w.xyz(pose)] for name,pose in frame.poses.items()}
        write(stream,row)

    try:
        receiver.bind(str(path))
        bound = True
        receiver.setblocking(False)
        native = subprocess.Popen([str(binary_path()),'robotic_arm'],stdin=subprocess.PIPE,
                                  stdout=subprocess.PIPE,env=dict(os.environ,GZ_TRANSPORT_RCVHWM='64'))
        os.set_blocking(native.stdout.fileno(),False)
        pids.update(collector=os.getpid(),native=native.pid)
        unprocessed = b''
        local = selectors.DefaultSelector()
        local.register(receiver,selectors.EVENT_READ,data='socket')
        local.register(native.stdout,selectors.EVENT_READ,data='native')
        try:
            with output.open('x') as stream:
                started = next_system = time.monotonic()
                while time.monotonic()-started < seconds:
                    for event,_ in local.select(.025):
                        if event.data=='socket':
                            raw,_,flags,_ = receiver.recvmsg(8192)
                            received = time.monotonic()
                            if flags & socket.MSG_TRUNC:
                                write(stream,dict(source='parse_error',received_s=received,
                                                  error='Truncated observer datagram'))
                            else:
                                packet(stream,raw,received)
                        else:
                            data = os.read(native.stdout.fileno(),8192)
                            if not data:
                                local.unregister(native.stdout)
                                write(stream,dict(source='native_exit',received_s=time.monotonic()))
                                continue
                            unprocessed += data
                            *lines,unprocessed = unprocessed.split(b'\n')
                            received = time.monotonic()
                            for line in lines:
                                packet(stream,line,received)
                    with lock:
                        rows = list(queued)
                        queued.clear()
                    for row in rows:
                        write(stream,row)
                    now = time.monotonic()
                    if now>=next_system:
                        write(stream,system_sample(pids))
                        next_system = now+.5
        finally:
            local.close()
    finally:
        if executor is not None:
            executor.shutdown(timeout_sec=1.)
            thread.join(timeout=1.)
            node.destroy_node()
            station.w.rclpy.shutdown()
        if native is not None:
            native.stdin.close()
            try:
                native.wait(timeout=2.)
            except subprocess.TimeoutExpired:
                native.terminate()
                native.wait(timeout=2.)
            native.stdout.close()
        receiver.close()
        if bound:
            path.unlink()


if __name__=='__main__':
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument('socket',type=Path)
    cli.add_argument('output',type=Path)
    cli.add_argument('manifest',type=Path)
    cli.add_argument('--seconds',type=int,default=60)
    cli.add_argument('--physics-only',action='store_true',help='Skip ROS subscriptions in a test world')
    args = cli.parse_args()
    if not 1<=args.seconds<=180:
        cli.error('--seconds must be between 1 and 180')
    collect(args.socket,args.output,args.manifest,args.seconds,not args.physics_only)
