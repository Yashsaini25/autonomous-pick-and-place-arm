"""Selected Gazebo model poses without in-runner full-scene callbacks."""

from collections import deque
from dataclasses import dataclass
import math
import os
from pathlib import Path
import socket
import subprocess
from threading import Event, Lock, Thread
import time

from gz.msgs.pose_pb2 import Pose

from demo import ROOT, w
from carry_feedback import CarryFeedbackError, Cylinder, PhysicsSample


@dataclass(frozen=True)
class Frame:
    source: int
    sequence: int
    sim_s: float
    producer_s: float
    received_s: float
    published_entities: int
    published_bytes: int
    poses: dict
    iteration: int | None = None
    pre_s: float | None = None
    collected_s: float | None = None
    robot: int | None = None
    joints: dict | None = None

    def timing(self):
        row = dict(source=self.source, sequence=self.sequence, sim_s=self.sim_s,
                   producer_s=self.producer_s, received_s=self.received_s,
                   published_entities=self.published_entities, published_bytes=self.published_bytes)
        if self.iteration is not None:
            row.update(iteration=self.iteration, pre_s=self.pre_s, collected_s=self.collected_s,
                       robot=self.robot, joints=self.joints)
        return row


def parse_frame(line, arrival):
    fields = line.split()
    source, sequence = map(int, fields[:2])
    sim_ns, producer_ns = map(float, fields[2:4])  # Legacy native reader uses scientific notation.
    entities, size = map(int, fields[4:6])
    if (source not in (0,1,2,3,4,5) or sequence<1 or entities<0 or size<0
            or not all(math.isfinite(ns) and ns>0 for ns in (sim_ns,producer_ns))):
        raise ValueError('Invalid Gazebo pose frame header')
    rows = fields[6:]
    extra = {}
    if source == 3:
        iteration, pre_ns, collected_ns, robot, joint_count = map(int,rows[:5])
        if (iteration<1 or robot<0 or not 0<pre_ns<=producer_ns<=collected_ns
                or not 0<=joint_count<=(len(rows)-5)//3):
            raise ValueError('Invalid physics observation header')
        joints = {}
        end = 5+3*joint_count
        for index in range(5,end,3):
            name, identity, position = rows[index:index+3]
            identity, position = int(identity), float(position)
            if name in joints or identity<=0 or not math.isfinite(position):
                raise ValueError('Invalid or duplicate physics joint observation')
            joints[name] = (identity,position)
        rows = rows[end:]
        extra.update(iteration=iteration,pre_s=pre_ns*1e-9,collected_s=collected_ns*1e-9,
                     robot=robot,joints=joints)
    if len(rows)%9 or (source in (2,3) and len(rows)//9 != entities):
        raise ValueError('Truncated Gazebo model pose frame')
    poses = {}
    for index in range(0,len(rows),9):
        name, identity, *coords = rows[index:index+9]
        values = tuple(map(float,coords))
        if len(values)!=7 or name in poses or not all(map(math.isfinite,values)):
            raise ValueError('Invalid or duplicate Gazebo model pose')
        if abs(sum(q*q for q in values[3:])-1.) > 1e-6:
            raise ValueError('Gazebo model pose quaternion is not normalized')
        pose = Pose(name=name,id=int(identity))
        pose.position.x,pose.position.y,pose.position.z = values[:3]
        pose.orientation.x,pose.orientation.y,pose.orientation.z,pose.orientation.w = values[3:]
        poses[name] = pose
    return Frame(source,sequence,sim_ns*1e-9,producer_ns*1e-9,arrival,entities,size,poses,**extra)


def verify_order(previous, frame):
    if previous is not None and (frame.source != previous.source
                                 or frame.sequence != previous.sequence+1
                                 or frame.sim_s <= previous.sim_s
                                 or frame.producer_s <= previous.producer_s
                                 or (frame.iteration is not None and
                                     frame.iteration <= previous.iteration)):
        raise CarryFeedbackError('Gazebo pose frame sequence gap or out-of-order timestamp')


def binary_path():
    default = ROOT/'logs/workstation-pose-reader-build/workstation_pose_reader'
    return Path(os.environ.get('WORKSTATION_POSE_READER',default))


class IsolatedTrace(w.PoseTrace):
    """Read physics observations or use split transport topics for diagnostics."""

    def __init__(self, cylinder_id, fixture_ids, cylinder_ids, joint_names=None):
        self.cylinder_id = cylinder_id
        self.static = set(fixture_ids)
        self.dynamic = set(cylinder_ids)
        self.fixtures = self.static | (self.dynamic-{cylinder_id})
        self.fixture_poses = {}
        self.samples = deque(maxlen=5000)
        self.active = deque(maxlen=128)
        self.joint_names = joint_names
        self.robot_identity = None
        self.frames = [None,None]
        self.rates = [deque(maxlen=8192),deque(maxlen=8192)]
        self.ids = {}
        self.latest_wall = 0.
        self.lock = Lock()
        self.ready = Event()
        self.finished = Event()
        self.error = None
        self.socket_path = os.environ.get('WORKSTATION_OBSERVER_SOCKET')
        self.child = None
        if joint_names and not self.socket_path:
            raise CarryFeedbackError('Synchronized physics feedback requires an observer socket')
        if self.socket_path:
            self.receiver = socket.socket(socket.AF_UNIX,socket.SOCK_DGRAM)
            try:
                self.receiver.bind(self.socket_path)
            except OSError:
                self.receiver.close()
                raise
            self.receiver.settimeout(.100)
        else:
            binary = binary_path()
            if not binary.is_file():
                raise CarryFeedbackError(f'Build the isolated Gazebo pose reader at {binary}')
            self.child = subprocess.Popen([str(binary),*sorted(self.static | self.dynamic)],
                                          stdin=subprocess.PIPE,stdout=subprocess.PIPE,text=True,
                                          bufsize=1,env=dict(os.environ,GZ_TRANSPORT_RCVHWM='64'))
        self.thread = Thread(target=self.receive,name='workstation-native-pose-reader',daemon=True)
        self.thread.start()
        if not self.ready.wait(3.) or self.error:
            self.close()
            raise CarryFeedbackError(self.error or 'Isolated Gazebo pose reader did not warm both sources')

    def receive(self):
        try:
            for line in self.packets():
                frame = parse_frame(line,time.monotonic())
                if frame.source in (4,5):
                    continue  # Supplemental transport telemetry belongs to the diagnostic collector.
                if bool(self.joint_names) != (frame.source==3):
                    raise CarryFeedbackError('Gazebo observer stream differs from the selected monitoring mode')
                required = self.dynamic if frame.source==1 else self.static | self.dynamic
                if set(frame.poses) != required:
                    raise CarryFeedbackError(f'Gazebo pose frame has unexpected names for source {frame.source}')
                with self.lock:
                    previous = self.frames[1] if frame.source == 1 else self.frames[0]
                    verify_order(previous,frame)
                    for name,pose in frame.poses.items():
                        if self.ids.setdefault(name,pose.id)!=pose.id:
                            raise CarryFeedbackError('Gazebo model identity changed during monitoring')
                    if self.joint_names:
                        arm, grip = self.joint_names
                        if not frame.robot or set(frame.joints) != set(arm+grip):
                            raise CarryFeedbackError('Gazebo physics observation has incomplete robot joints')
                        identity = (frame.robot,*(frame.joints[name][0] for name in arm+grip))
                        if self.robot_identity is None:
                            self.robot_identity = identity
                        elif self.robot_identity != identity:
                            raise CarryFeedbackError('Gazebo robot or joint identity changed during monitoring')
                    if frame.source!=1:
                        self.frames[0] = frame
                        self.rates[0].append(frame.timing())
                        self.fixture_poses.update({name:frame.poses[name] for name in self.static})
                    if frame.source!=0:
                        self.frames[1] = frame
                        self.rates[1].append(frame.timing())
                        pose = frame.poses[self.cylinder_id]
                        self.samples.append((frame.sim_s,pose))
                        self.latest_wall = frame.producer_s
                        observation = (frame.sequence,frame.sim_s,frame.producer_s,
                                       frame.received_s,w.xyz(pose))
                        if self.joint_names:
                            positions = tuple(frame.joints[name][1] for name in arm+grip)
                            self.active.append(PhysicsSample(*observation,frame.iteration,
                                                             positions[:len(arm)],positions[len(arm):]))
                        else:
                            self.active.append(Cylinder(*observation))
                        self.fixture_poses.update({name:frame.poses[name] for name in self.dynamic
                                                   if name!=self.cylinder_id})
                    if all(self.frames):
                        self.ready.set()
            if not self.finished.is_set():
                self.error = 'Isolated Gazebo pose reader exited'
        except (OSError,ValueError,CarryFeedbackError) as error:
            if not self.finished.is_set():
                self.error = str(error)
        finally:
            self.ready.set()

    def packets(self):
        if self.child is not None:
            yield from self.child.stdout
            return
        while not self.finished.is_set():
            try:
                yield self.receiver.recv(4096).decode()
            except TimeoutError:
                continue

    def check_sources(self, clock_sim_s):
        if self.error:
            raise CarryFeedbackError(self.error)
        with self.lock:
            frames = tuple(self.frames)
        now = time.monotonic()
        if any(frame is None or not 0 <= now-frame.producer_s <= 1.
               or abs(clock_sim_s-frame.sim_s)>1. for frame in frames):
            raise CarryFeedbackError('Gazebo fixture or cylinder observation exceeded 1 s freshness')

    def snapshot(self):
        if self.error:
            raise CarryFeedbackError(self.error)
        with self.lock:
            return tuple(self.active), self.frames[0].sim_s

    def evidence(self):
        with self.lock:
            return dict(error=self.error, full=list(self.rates[0]), dynamic=list(self.rates[1]))

    def close(self):
        self.finished.set()
        if self.child is None:
            self.thread.join(timeout=.2)
            self.receiver.close()
            Path(self.socket_path).unlink()
            return
        self.child.stdin.close()
        try:
            self.child.wait(timeout=1.)
        except subprocess.TimeoutExpired:
            self.child.kill()
            self.child.wait()
        self.thread.join(timeout=1.)
        self.child.stdout.close()
