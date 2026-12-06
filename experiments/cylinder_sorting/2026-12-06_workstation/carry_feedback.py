"""Bounded pose and joint correlation for the workstation carry guard."""

from bisect import bisect_left
from collections import deque
from dataclasses import dataclass
import json
import math
import os
from pathlib import Path
import subprocess
import sys
from threading import Event, Lock, Thread
import time

MAX_AGE = .100
MAX_BRACKET = .075
LIMIT_M = .004
DYNAMIC_TOPIC = '/world/empty/dynamic_pose/info'


class CarryFeedbackError(RuntimeError):
    pass


@dataclass(frozen=True)
class Arm:
    sim_s: float
    wall_s: float
    joints: tuple


@dataclass(frozen=True)
class Cylinder:
    sequence: int
    sim_s: float
    producer_s: float
    wall_s: float
    xyz: tuple


@dataclass(frozen=True)
class PhysicsSample(Cylinder):
    iteration: int
    joints: tuple
    gripper: tuple


def check_live_inputs(arms, poses, now, clock):
    if not arms or not 0 <= now-arms[-1].wall_s <= MAX_AGE:
        raise CarryFeedbackError('Carry arm feedback exceeds 100 ms wall freshness')
    if not poses or not 0 <= now-poses[-1].producer_s <= MAX_AGE:
        raise CarryFeedbackError('Carry cylinder feedback exceeds 100 ms wall freshness')
    latest = arms[-1]
    if clock is not None:
        clock_sim_s, clock_wall_s = clock
        if not 0 <= now-clock_wall_s <= MAX_AGE:
            raise CarryFeedbackError('Carry simulation clock exceeds 100 ms wall freshness')
        if max(abs(clock_sim_s-latest.sim_s),abs(clock_sim_s-poses[-1].sim_s)) > MAX_AGE:
            raise CarryFeedbackError('Carry feedback is more than 100 ms from the simulation clock')
    if abs(latest.sim_s-poses[-1].sim_s) > MAX_AGE:
        raise CarryFeedbackError('Carry pose and arm streams differ by more than 100 ms simulation time')


def joint_bracket(arms, pose_sim_s):
    index = bisect_left(arms, pose_sim_s, key=lambda arm: arm.sim_s)
    if index < len(arms) and arms[index].sim_s == pose_sim_s:
        return arms[index], arms[index]
    if index == 0 or index == len(arms):
        raise CarryFeedbackError('Missing arm feedback on both sides of carry pose timestamp')
    older, newer = arms[index-1:index+1]
    if newer.sim_s-older.sim_s > MAX_BRACKET:
        raise CarryFeedbackError('Carry arm feedback bracket exceeds 75 ms')
    return older, newer


def interpolate(arms, pose_sim_s):
    older, newer = joint_bracket(arms, pose_sim_s)
    if older is newer:
        return older.joints, (older.sim_s, newer.sim_s)
    u = (pose_sim_s-older.sim_s)/(newer.sim_s-older.sim_s)
    return (tuple(a+u*(b-a) for a,b in zip(older.joints, newer.joints, strict=True)),
            (older.sim_s, newer.sim_s))


class Alignment:
    """Require a fresh comparison throughout carry, including while a bracket arrives."""

    def __init__(self):
        self.last = None
        self.rows = deque(maxlen=8192)
        self.peak_m = 0.

    def check(self, arms, poses, now, project, fixture_sim_s=None, clock=None):
        check_live_inputs(arms,poses,now,clock)
        latest = arms[-1]

        if self.last is None:
            # Arm is still stationary at admission. Discard buffered history
            # and establish a comparison with the newest already bracketed pose.
            pending = [pose for pose in poses if pose.sim_s <= latest.sim_s][-1:]
        else:
            pending = [pose for pose in poses if pose.sequence > self.last.sequence]
            if pending and pending[0].sequence != self.last.sequence+1:
                raise CarryFeedbackError('Carry cylinder feedback queue dropped an observation')
        for pose in pending:
            if pose.sim_s > latest.sim_s:
                break
            producer_age = now-pose.producer_s
            receipt_age = now-pose.wall_s
            sim_age = latest.sim_s-pose.sim_s
            if (not 0 <= producer_age <= MAX_AGE or not 0 <= receipt_age <= MAX_AGE
                    or sim_age > MAX_AGE):
                raise CarryFeedbackError(
                    f'Unpaired carry cylinder feedback is older than 100 ms '
                    f'(pose {pose.sim_s:.6f} s, arm {latest.sim_s:.6f} s, '
                    f'producer {1000*producer_age:.2f} ms, receipt {1000*receipt_age:.2f} ms, '
                    f'simulation {1000*sim_age:.2f} ms)')
            if self.last is not None and (
                    pose.sequence != self.last.sequence+1 or
                    not 0 < pose.sim_s-self.last.sim_s <= MAX_AGE):
                raise CarryFeedbackError('Carry cylinder feedback has a sequence or timestamp gap')
            joints, bracket = interpolate(arms, pose.sim_s)
            expected = tuple(map(float, project(joints)))
            error = math.dist(pose.xyz, expected)
            self.rows.append(dict(sequence=pose.sequence, pose_sim_s=pose.sim_s,
                                  pose_producer_monotonic_s=pose.producer_s,
                                  pose_received_monotonic_s=pose.wall_s, checked_monotonic_s=now,
                                  latest_arm_sim_s=latest.sim_s,
                                  latest_arm_received_monotonic_s=latest.wall_s,
                                  fixture_pose_sim_s=fixture_sim_s,
                                  clock=clock,
                                  bracket_sim_s=bracket, arm_joints_rad=joints,
                                  observed_xyz_m=pose.xyz, expected_xyz_m=expected,
                                  attachment_error_mm=1000*error))
            self.peak_m = max(self.peak_m, error)
            if not math.isfinite(error) or error > LIMIT_M:
                raise CarryFeedbackError('Cylinder departed the time-aligned attachment by more than 4 mm during carry')
            self.last = pose

        if (self.last is None or now-self.last.producer_s > MAX_AGE
                or latest.sim_s-self.last.sim_s > MAX_AGE):
            raise CarryFeedbackError('No fresh time-aligned carry comparison within 100 ms')


class PhysicsAlignment(Alignment):
    """Check attachment from a single physics iteration with independent ROS liveness."""

    def check(self, arms, poses, now, project, fixture_sim_s=None, clock=None):
        if clock is None:
            raise CarryFeedbackError('Independent carry simulation clock is unavailable')
        check_live_inputs(arms,poses,now,clock)
        pending = poses[-1:] if self.last is None else (
            pose for pose in poses if pose.sequence>self.last.sequence)
        for pose in pending:
            if (not 0<=now-pose.producer_s<=MAX_AGE or not 0<=now-pose.wall_s<=MAX_AGE
                    or abs(clock[0]-pose.sim_s)>MAX_AGE):
                raise CarryFeedbackError('Physics attachment observation exceeds 100 ms freshness')
            if self.last is not None and (
                    pose.sequence!=self.last.sequence+1 or pose.iteration<=self.last.iteration
                    or not 0<pose.sim_s-self.last.sim_s<=MAX_AGE
                    or not 0<pose.producer_s-self.last.producer_s<=MAX_AGE):
                raise CarryFeedbackError('Physics attachment observation has a sequence or timestamp gap')
            expected = tuple(map(float,project(pose.joints,pose.gripper)))
            error = math.dist(pose.xyz,expected)
            self.rows.append(dict(sequence=pose.sequence,iteration=pose.iteration,
                                  pose_sim_s=pose.sim_s,pose_producer_monotonic_s=pose.producer_s,
                                  pose_received_monotonic_s=pose.wall_s,checked_monotonic_s=now,
                                  latest_arm_sim_s=arms[-1].sim_s,
                                  latest_arm_received_monotonic_s=arms[-1].wall_s,clock=clock,
                                  arm_joints_rad=pose.joints,gripper_joints_rad=pose.gripper,
                                  observed_xyz_m=pose.xyz,expected_xyz_m=expected,
                                  attachment_error_mm=1000*error))
            self.peak_m = max(self.peak_m,error)
            if not math.isfinite(error) or error>LIMIT_M:
                raise CarryFeedbackError('Cylinder departed the physics attachment by more than 4 mm during carry')
            self.last = pose

        # Cross-check whichever prior sample can be compared with independent
        # controller feedback. Attachment checks never wait for that bracket.
        comparable = next((pose for pose in reversed(poses) if pose.sim_s<=arms[-1].sim_s),None)
        if comparable is not None and 0<=now-comparable.producer_s<=MAX_AGE:
            try:
                joints,_ = interpolate(arms,comparable.sim_s)
            except CarryFeedbackError:
                return  # Independent wall and simulation liveness still applies.
            if max(abs(q-r) for q,r in zip(joints,comparable.joints,strict=True))>.02:
                raise CarryFeedbackError('Physics arm state disagrees with independent controller feedback by over 0.02 rad')


class SimulationClock:
    def __init__(self, node):
        from rclpy.qos import QoSProfile, ReliabilityPolicy
        from rosgraph_msgs.msg import Clock

        self.latest = None
        self.error = None
        node.create_subscription(Clock, '/clock', self.receive,
                                 QoSProfile(depth=1,reliability=ReliabilityPolicy.BEST_EFFORT))

    def receive(self, message):
        stamp = message.clock.sec+message.clock.nanosec*1e-9
        if self.latest is None or stamp > self.latest[0]:
            self.latest = (stamp,time.monotonic())
        elif stamp < self.latest[0]:
            self.error = 'Independent carry simulation clock regressed'

    def sample(self):
        if self.error:
            raise CarryFeedbackError(self.error)
        if self.latest is None:
            raise CarryFeedbackError('Independent carry simulation clock is unavailable')
        return self.latest


class CarryWorker:
    """Continue consuming bounded pairs while the action executor handles ROS."""

    def __init__(self, sources, project, alignment=None):
        self.sources = sources
        self.project = project
        self.alignment = alignment if alignment is not None else Alignment()
        self.ready = Event()
        self.stop = Event()
        self.error = None
        self.failure_context = None
        self.thread = Thread(target=self.compare, name='workstation-carry-correlator', daemon=True)

    def __enter__(self):
        self.thread.start()
        if not self.ready.wait(MAX_AGE) or self.error:
            self.__exit__()
            raise CarryFeedbackError(self.error or 'No fresh matched pose at carry admission')
        return self

    def compare(self):
        arms, poses, clock = (), (), None
        try:
            while not self.stop.is_set():
                arms, poses, fixture_sim_s, clock = self.sources()
                self.alignment.check(arms,poses,time.monotonic(),self.project,fixture_sim_s,clock)
                self.ready.set()
                self.stop.wait(.005)
        except Exception as error:
            self.failure_context = dict(wall_s=time.monotonic(),clock=clock,
                                        arm=[vars(x) for x in arms[-12:]],
                                        poses=[vars(x) for x in poses[-12:]])
            self.error = str(error)
        finally:
            self.ready.set()

    def check(self):
        if self.error:
            raise CarryFeedbackError(self.error)
        last = self.alignment.last
        if not self.thread.is_alive() or last is None or time.monotonic()-last.producer_s > MAX_AGE:
            raise CarryFeedbackError('Carry correlator has no verified comparison younger than 100 ms')

    def __exit__(self, *_):
        self.stop.set()
        self.thread.join(timeout=.5)


class PoseFeed:
    """Read a single model from the smaller Gazebo dynamic feed in its own process."""

    def __init__(self, identity):
        self.identity = identity
        self.poses = deque(maxlen=64)
        self.lock = Lock()
        self.ready = Event()
        self.error = None

    def __enter__(self):
        env = dict(os.environ, GZ_TRANSPORT_RCVHWM='64')
        self.child = subprocess.Popen([sys.executable, str(Path(__file__).resolve()), self.identity],
                                      env=env, stdin=subprocess.PIPE, stdout=subprocess.PIPE,
                                      text=True, bufsize=1)
        self.thread = Thread(target=self.receive, name='carry-pose-reader', daemon=True)
        self.thread.start()
        if not self.ready.wait(2.) or self.error:
            self.__exit__(None, None, None)
            raise CarryFeedbackError(self.error or 'Isolated Gazebo carry pose feed did not start')
        return self

    def receive(self):
        try:
            for line in self.child.stdout:
                received = time.monotonic()
                seq, sim, producer, xyz = json.loads(line)
                if len(xyz)!=3 or not all(map(math.isfinite, (sim, producer,*xyz))):
                    raise ValueError('Invalid pose data from Gazebo carry reader')
                with self.lock:
                    self.poses.append(Cylinder(seq,sim,producer,received,tuple(xyz)))
                self.ready.set()
            self.error = 'Isolated Gazebo carry reader exited'
        except (OSError, ValueError) as error:
            self.error = str(error)
        finally:
            self.ready.set()

    def snapshot(self):
        if self.error:
            raise CarryFeedbackError(self.error)
        with self.lock:
            return tuple(self.poses)

    def __exit__(self, *_):
        self.child.stdin.close()
        try:
            self.child.wait(timeout=1.)
        except subprocess.TimeoutExpired:
            self.child.kill()
            self.child.wait()
        self.thread.join(timeout=1.)
        self.child.stdout.close()


def serve(identity):
    from gz.msgs.pose_v_pb2 import Pose_V
    from gz.transport import Node

    sequence = 0
    os.set_blocking(sys.stdout.fileno(), False)

    def receive(message):
        nonlocal sequence
        received = time.monotonic()
        match = next((pose for pose in message.pose if pose.name==identity), None)
        if match is None:
            return
        sequence += 1
        stamp = message.header.stamp
        xyz = (match.position.x,match.position.y,match.position.z)
        packet = json.dumps((sequence,stamp.sec+stamp.nsec*1e-9,received,xyz)).encode()+b'\n'
        try:
            os.write(sys.stdout.fileno(), packet)
        except BlockingIOError:
            # A sequence discontinuity is rejected by the parent monitor.
            pass

    node = Node()
    if not node.subscribe(Pose_V,DYNAMIC_TOPIC,receive):
        raise RuntimeError('Could not subscribe to Gazebo dynamic cylinder poses')
    sys.stdin.read()
    node.unsubscribe(DYNAMIC_TOPIC)


if __name__ == '__main__':
    serve(sys.argv[1])
