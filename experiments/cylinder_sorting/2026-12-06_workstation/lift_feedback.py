"""Correlate the lift controller result with Gazebo's timestamped physics state."""

from dataclasses import dataclass
import json
from math import cos, isfinite, sin
from pathlib import Path
import select
import subprocess
import sys
from threading import Condition, Event, Thread
import time

from gz.msgs.empty_pb2 import Empty
from gz.msgs.pose_pb2 import Pose
from gz.msgs.pose_v_pb2 import Pose_V
from gz.msgs.serialized_map_pb2 import SerializedStepMap
from gz.transport import Node

if __name__ != '__main__':
    from demo import pilot, same_pose, w

WORLD = '/world/empty'
DYNAMIC_TOPIC = WORLD + '/dynamic_pose/info'
STATE_SERVICE = WORLD + '/state'
# Gazebo Sim registers these with gz::common::hash64 (FNV-1a).
NAME_COMPONENT = 17448053894352336366
MODEL_COMPONENT = 15483128506684855746
POSE_COMPONENT = 10918813941671183356
# Transport budgets. The first coherent observation is evaluated regardless
# of its height. These windows never poll for increasing displacement.
WALL_WINDOW_S = .500
SIM_SKEW_S = .100
DISCOVERY_WINDOW_S = 2.


def seconds(stamp):
    return stamp.sec + stamp.nsec*1e-9


def pose_from_component(data):
    """Decode Gazebo's Pose3d stream format, XYZ followed by roll/pitch/yaw."""
    x, y, z, roll, pitch, yaw = map(float, data.split())
    w.require(all(map(isfinite, (x, y, z, roll, pitch, yaw))), 'Invalid Gazebo pose component')
    cr, cp, cy = (cos(angle/2) for angle in (roll, pitch, yaw))
    sr, sp, sy = (sin(angle/2) for angle in (roll, pitch, yaw))
    pose = Pose()
    pose.position.x, pose.position.y, pose.position.z = x, y, z
    pose.orientation.x = sr*cp*cy - cr*sp*sy
    pose.orientation.y = cr*sp*cy + sr*cp*sy
    pose.orientation.z = cr*cp*sy - sr*sp*cy
    pose.orientation.w = cr*cp*cy + sr*sp*sy
    return pose


@dataclass(frozen=True)
class Observation:
    source: str
    sim_s: float
    received_s: float
    entity: int
    pose: Pose

    def record(self):
        return dict(source=self.source, sim_s=self.sim_s, received_monotonic_s=self.received_s,
                    entity=self.entity, xyz_m=w.xyz(self.pose), quaternion=w.quaternion(self.pose))


def first_correlated(samples, state, since):
    """Select by identity and time only, never by pose or lift height."""
    return next((sample for sample in samples if sample.entity==state.entity
                 and sample.received_s >= since
                 and state.sim_s <= sample.sim_s <= state.sim_s+SIM_SKEW_S), None)


def serve_state(identity):
    """Run the state service client without any transport subscription callbacks."""
    node = Node()
    for command in sys.stdin:
        start = time.monotonic()
        ok, step = node.request(STATE_SERVICE, Empty(), Empty, SerializedStepMap, int(command))
        received = time.monotonic()
        records = [(eid, entity.components[POSE_COMPONENT].component.decode())
                   for eid, entity in step.state.entities.items()
                   if MODEL_COMPONENT in entity.components and NAME_COMPONENT in entity.components
                   and POSE_COMPONENT in entity.components
                   and entity.components[NAME_COMPONENT].component == identity.encode()]
        print(json.dumps(dict(ok=ok, request_monotonic_s=start, reply_monotonic_s=received,
                              paused=step.stats.paused, iterations=step.stats.iterations,
                              sim_s=seconds(step.stats.sim_time), records=records)), flush=True)


class LiftFeedback:
    def __init__(self, identity, output):
        self.identity = identity
        self.output = output
        self.node = Node()
        self.ready = Condition()
        self.dynamic = []
        self.epochs = []
        self.result = None
        self.stop_probe = Event()
        self.probe = None
        self.in_motion = None
        self.post_probe = None
        self.post_state = None

    def __enter__(self):
        self.reader = subprocess.Popen(
            [sys.executable, str(Path(__file__).resolve()), self.identity],
            stdin=subprocess.PIPE, stdout=subprocess.PIPE, text=True, bufsize=1)
        if not self.node.subscribe(Pose_V, DYNAMIC_TOPIC, self.receive):
            self.close_reader()
            raise RuntimeError('Could not subscribe to dynamic Gazebo cylinder poses')
        return self

    def close_reader(self):
        try:
            try:
                self.reader.stdin.close()
            except BrokenPipeError:
                pass
            try:
                self.reader.wait(timeout=.15)
            except subprocess.TimeoutExpired:
                self.reader.terminate()
                try:
                    self.reader.wait(timeout=1.)
                except subprocess.TimeoutExpired:
                    self.reader.kill()
                    self.reader.wait()
        finally:
            self.reader.stdout.close()

    def __exit__(self, kind, error, _):
        self.stop_probe.set()
        for probe in (self.probe, self.post_probe):
            if probe is not None:
                probe.join(timeout=WALL_WINDOW_S+.1)
        try:
            self.close_reader()
        finally:
            self.node.unsubscribe(DYNAMIC_TOPIC)
            with self.ready:
                samples = [sample.record() for sample in self.dynamic]
            pilot.atomic(self.output, dict(identity=self.identity, controller_result=self.result,
                         in_motion_state=self.in_motion,
                         dynamic_samples=samples, checks=self.epochs,
                         error=None if error is None else str(error)))

    def receive(self, message):
        received = time.monotonic()
        for pose in message.pose:
            if pose.name == self.identity:
                sample = Observation(DYNAMIC_TOPIC, seconds(message.header.stamp),
                                     received, pose.id, pose)
                with self.ready:
                    self.dynamic.append(sample)
                    self.ready.notify_all()
                break

    def controller_result(self, received_s, feedback_sim_s, legacy_sim_s, controller_state):
        self.result = dict(result_monotonic_s=received_s, action_feedback_sim_s=feedback_sim_s,
                           legacy_pose_sim_s=legacy_sim_s,
                           controller_state_sim_s=controller_state.get('arm_sim_stamp'),
                           controller_state_received_monotonic_s=controller_state.get('arm_stamp'),
                           controller_state_tracking_error_rad=controller_state.get('tracking_error'))
        self.stop_probe.set()
        if self.probe is not None and self.probe.is_alive():
            return
        deadline = received_s+WALL_WINDOW_S
        row = dict(phase='post_lift', deadline_monotonic_s=deadline)
        self.epochs.append(row)

        def capture():
            self.post_state = self.capture_state(row, deadline)

        # Request the physics iteration at action completion. The arm's
        # normal endpoint validation still runs before admitting this pose.
        self.post_probe = Thread(target=capture, name='workstation-lift-result', daemon=True)
        self.post_probe.start()

    def capture_state(self, row, deadline):
        try:
            return self.read_state(row, deadline)
        except (OSError, RuntimeError, ValueError) as error:
            row['error'] = str(error)
            return None

    def capture_in_motion(self, executing, arm_state):
        def capture():
            first = None
            while not self.stop_probe.wait(.01):
                stamp = arm_state().get('arm_sim_stamp')
                if not executing() or stamp is None:
                    continue
                if first is None:
                    first = stamp
                if stamp-first >= .75:
                    row = dict(controller_sim_s=stamp, sample_started_monotonic_s=time.monotonic())
                    self.in_motion = row
                    self.capture_state(row, row['sample_started_monotonic_s']+WALL_WINDOW_S)
                    return

        self.probe = Thread(target=capture, name='workstation-lift-state', daemon=True)
        self.probe.start()

    def read_state(self, row, deadline):
        start = time.monotonic()
        row['request_dispatch_monotonic_s'] = start
        w.require(start < deadline, 'Gazebo observation window expired before state request')
        self.reader.stdin.write(f'{max(1, int((deadline-start)*1000))}\n')
        self.reader.stdin.flush()
        readable, _, _ = select.select([self.reader.stdout], [], [], max(0., deadline-time.monotonic()))
        w.require(readable and time.monotonic() <= deadline,
                  'Gazebo state reader exceeded the observation window')
        reply = json.loads(self.reader.stdout.readline())
        row['service_response'] = reply
        w.require(reply['ok'] and reply['reply_monotonic_s'] <= deadline
                  and not reply['paused'] and reply['iterations'] > 0,
                  'Gazebo state response was missing, paused or outside the observation window')
        w.require(len(reply['records'])==1, 'Gazebo state does not contain exactly one expected cylinder model')
        identity, encoded = reply['records'][0]
        state = Observation(STATE_SERVICE, reply['sim_s'], reply['reply_monotonic_s'], identity,
                            pose_from_component(encoded))
        row['state'] = state.record()
        return state

    def correlate(self, phase, check, expected=None, stationary_arm_state=None):
        check()
        after = phase=='post_lift'
        if after:
            w.require(self.result is not None, 'Lift controller result timestamp unavailable')
            if self.probe is not None:
                w.require(not self.probe.is_alive() and self.in_motion and 'state' in self.in_motion
                          and self.in_motion['state']['received_monotonic_s'] <
                          self.result['result_monotonic_s'],
                          'Independent in-motion Gazebo state was unavailable before lift completion')
        started = self.result['result_monotonic_s'] if after else time.monotonic()
        # Allow Gazebo Transport discovery while still stationary. The
        # already connected subscriber and service client are kept for lift.
        deadline = started + (WALL_WINDOW_S if after or stationary_arm_state else DISCOVERY_WINDOW_S)
        if after:
            w.require(self.post_probe is not None, 'Gazebo state request did not start at lift completion')
            self.post_probe.join(timeout=max(0., deadline-time.monotonic()))
            row = self.epochs[-1]
            state = self.post_state
            w.require(not self.post_probe.is_alive() and state is not None,
                      row.get('error','Gazebo state snapshot unavailable at lift completion'))
            stamps = [self.result[k] for k in ('action_feedback_sim_s','controller_state_sim_s')]
            w.require(all(stamp is not None and isfinite(stamp) and stamp > 0. for stamp in stamps)
                      and all(0. <= state.sim_s-stamp <= SIM_SKEW_S for stamp in stamps),
                      'Controller feedback and Gazebo state do not share a fresh lift timestamp')
        else:
            row = dict(phase=phase, deadline_monotonic_s=deadline)
            self.epochs.append(row)
            state = self.read_state(row, deadline)
        with self.ready:
            sample = first_correlated(self.dynamic, state, started)
            while sample is None and time.monotonic() < deadline:
                self.ready.wait(timeout=max(0., deadline-time.monotonic()))
                sample = first_correlated(self.dynamic, state, started)
        check()
        w.require(sample is not None and sample.received_s <= deadline,
                  'No fresh dynamic cylinder sample agrees in time with the Gazebo state request')
        row['dynamic'] = sample.record()
        if stationary_arm_state:
            arm = stationary_arm_state()
            row['stationary_arm_state'] = arm
            stamp = arm.get('arm_sim_stamp')
            w.require(stamp is not None and abs(stamp-state.sim_s) <= SIM_SKEW_S,
                      'Stationary ROS controller and Gazebo clocks did not agree')
        w.require(same_pose(sample.pose, state.pose),
                  'Time-correlated Gazebo dynamic and full-state cylinder poses disagree')
        if expected is not None:
            row['expected_xyz_m'] = w.xyz(expected)
            w.require(same_pose(expected, state.pose), 'Pre-lift cylinder pose disagrees with fresh Gazebo state')
        return sample.pose


if __name__ == '__main__':
    serve_state(sys.argv[1])
