"""Run the approved cylinder-only tests against the configured open bins."""

import argparse
import json
import math
from pathlib import Path
import sys
import threading
import time

import numpy as np

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[2]
sys.path[:0] = [str(ROOT / 'scripts'), str(ROOT / 'experiments/yaw_sweep'),
                str(ROOT / 'experiments/cylinder_sorting/2026-11-29_open_bins')]
import bin_geometry as bins
from restore_cylinder_scene import available_memory, objects, verify_pose, WORLD
from sorting_layout import CYLINDER_ID, load

OFFSETS = ((0., 0.), (.010, 0.), (-.010, 0.), (0., .010), (0., -.010))
HEIGHT = DIAMETER = .020


def xyz(pose):
    return pose.position.x, pose.position.y, pose.position.z


def quaternion(pose):
    q = pose.orientation
    return q.x, q.y, q.z, q.w


def geometry(pose, bin_spec):
    """Cylinder projection in bin axes, including tilt and cap height."""
    position = np.asarray(xyz(pose))
    qx, qy, qz, qw = quaternion(pose)
    axis = np.array([2*(qx*qz+qy*qw), 2*(qy*qz-qx*qw), 1-2*(qx*qx+qy*qy)])
    cosine, sine = math.cos(bin_spec.yaw), math.sin(bin_spec.yaw)
    to_local = np.array([[cosine, sine, 0.], [-sine, cosine, 0.], [0., 0., 1.]])
    direction = to_local @ axis
    center = to_local @ (position - bin_spec.xyz)
    extent = (HEIGHT/2 * abs(direction) + DIAMETER/2 *
              np.sqrt(np.maximum(0., 1.-direction**2)))
    inside_gap = bins.INNER/2 - abs(center[:2]) - extent[:2]
    return float(min(inside_gap)), float(center[2]-extent[2]), float(center[2]+extent[2])


class PoseTrace:
    def __init__(self, gz, fixtures=()):
        from gz.msgs.pose_v_pb2 import Pose_V
        self.gz = gz
        self.topic = f'{WORLD}/pose/info'
        self.samples = []
        self.fixtures = set(fixtures)
        self.fixture_poses = {}
        self.latest_wall = 0.
        self.lock = threading.Lock()
        if not gz.subscribe(Pose_V, self.topic, self.observe):
            raise RuntimeError('Cannot subscribe to Gazebo model poses.')

    def observe(self, msg):
        stamp = msg.header.stamp.sec + 1e-9*msg.header.stamp.nsec
        with self.lock:
            for pose in msg.pose:
                if pose.name == CYLINDER_ID:
                    self.samples.append((stamp, pose))
                    self.latest_wall = time.monotonic()
                if pose.name in self.fixtures:
                    self.fixture_poses[pose.name] = pose

    def close(self):
        self.gz.unsubscribe(self.topic)

    def clear(self):
        with self.lock:
            self.samples.clear()

    def settled(self, bin_spec=None, target=None):
        deadline = time.monotonic() + 25.
        first = None
        while time.monotonic() < deadline:
            available_memory()
            with self.lock:
                samples = list(self.samples)
            if not samples:
                time.sleep(.025)
                continue
            stamp, pose = samples[-1]
            if first is None:
                if target is None:
                    first = samples[0][0]
                else:
                    # Ignore poses queued before Gazebo applied set_pose.
                    located = next((s for s,p in samples
                                    if math.dist(xyz(p), target) < .002), None)
                    if located is not None:
                        first = located
            if first is None:
                time.sleep(.025)
                continue
            traces = [(s,p) for s,p in samples if s >= first]
            if bin_spec is not None:
                for _, item in traces:
                    gap, _, top = geometry(item, bin_spec)
                    if gap < -.006 and top < bins.RIM:
                        return traces, False
            stable = [(s,p) for s,p in traces if s >= stamp-.55]
            if len(stable) >= 5 and stamp-first >= 1.0 and stamp-stable[0][0] >= .45:
                angular = [2*math.acos(min(1., abs(sum(a*b for a,b in zip(quaternion(p), quaternion(pose),
                                                                         strict=True)))))
                           for _,p in stable]
                if (max(math.dist(xyz(p), xyz(pose)) for _,p in stable) <= .00015
                        and max(angular) <= .005):
                    return traces, True
            time.sleep(.025)
        raise RuntimeError('The cylinder did not provide a verified drop and settling trace.')


def set_cylinder(gz, target):
    from gz.msgs.boolean_pb2 import Boolean
    from gz.msgs.pose_pb2 import Pose
    available_memory()
    pose = Pose(name=CYLINDER_ID)
    pose.position.x, pose.position.y, pose.position.z = target
    pose.orientation.w = 1.
    ok, result = gz.request(f'{WORLD}/set_pose', pose, Pose, Boolean, 5000)
    confirmed = bool(ok and result.data)
    if not confirmed:
        from restore_scene import read_poses
        log_path = Path(__file__).with_name('unconfirmed_replies.jsonl')
        with log_path.open('a') as log:
            log.write(json.dumps({'event': 'unconfirmed_reply', 'target_xyz_m': target})+'\n')
        observed = read_poses(gz, {CYLINDER_ID})[CYLINDER_ID]
        observation = {'target_xyz_m': target, 'gazebo_xyz_m': xyz(observed),
                       'error_mm': 1000*math.dist(xyz(observed), target)}
        with log_path.open('a') as log:
            log.write(json.dumps(observation)+'\n')
        print('Unconfirmed set_pose readback:', json.dumps(observation), flush=True)
        if observation['error_mm'] > .1:
            raise RuntimeError('Unconfirmed set_pose did not independently match target within 0.1 mm.')
    return confirmed


def test_result(spec, xy, samples, settled):
    stamp, final = samples[-1]
    relevant = [(s, geometry(pose, spec)) for s, pose in samples]
    wall_samples = [(s, gap) for s, (gap, bottom, top) in relevant
                    if bottom <= bins.RIM and top >= spec.floor_z_m]
    wall_gap = min((gap for _, gap in wall_samples), default=None)
    gap, bottom, _ = geometry(final, spec)
    contained = bool(settled and gap >= -.0001 and abs(bottom-spec.floor_z_m) <= .001)
    return dict(bin=spec.name, offset_mm=[1000*v for v in xy], final_xyz_m=xyz(final),
                final_quaternion_xyzw=quaternion(final), settled=settled, contained=contained,
                nearest_sampled_wall_gap_mm=None if wall_gap is None else 1000*wall_gap,
                wall_bounce=('no wall approach in pose samples' if wall_gap is not None and wall_gap > .001
                             else 'pose samples do not resolve direct wall contact'),
                sample_count=len(samples), simulated_duration_s=stamp - samples[0][0],
                maximum_sample_interval_s=max((b[0]-a[0] for a,b in zip(samples, samples[1:])), default=0.))


def run(output):
    from gz.transport import Node
    import rclpy
    from restore_scene import read_poses
    from robot_arm_control.reset_pick_start import ARM, GRIPPER, INITIAL, ResetPickStart
    from sim_probe import CONTROLLERS, controller_states, moveit_scene

    specs = objects(load())
    fixtures = [spec for spec in specs if spec.floor_z_m is not None]
    if len(fixtures) < 2:
        raise RuntimeError('The drop tests require a verified layout with at least two bins.')
    pick = specs[-1]
    names = {spec.name for spec in specs}
    gz = Node()
    rclpy.init(args=['--ros-args', '--disable-external-lib-logs', '--disable-rosout-logs'])
    node = ResetPickStart('verify_cylinder_drop_tests')
    test_log = {'trials': [], 'pick_pose_restored': False}
    trace = None
    try:
        measured = read_poses(gz, names)
        scene = moveit_scene(node)
        controls = controller_states(node)
        if any(controls.get(name) != 'active' for name in CONTROLLERS):
            raise RuntimeError('A controller is not active before the drop tests.')
        joints = dict(zip(scene.robot_state.joint_state.name, scene.robot_state.joint_state.position))
        # Batch 5 runs cylinder-only drops before the separately approved home
        # motion. The freshly spawned robot is at its zero initialization.
        # Validate that live pose and keep the existing before/after drift check.
        from moveit_msgs.srv import GetStateValidity
        validity = node.call(GetStateValidity, '/check_state_validity',
                             GetStateValidity.Request(robot_state=scene.robot_state))
        if not validity.valid:
            raise RuntimeError('MoveIt reports a collision at the live arm pose.')
        if max(abs(joints[n]) for n in GRIPPER) > .002 or scene.robot_state.attached_collision_objects:
            raise RuntimeError('The gripper must be open and MoveIt must have no attached object.')
        moveit_objects = {o.id: o for o in scene.world.collision_objects}
        for spec in specs:
            verify_pose(spec.name, measured[spec.name], spec.xyz, spec.yaw)
            verify_pose(spec.name, moveit_objects[spec.name].pose, spec.xyz, spec.yaw)
        trace = PoseTrace(gz)
        for spec in fixtures:
            for offset in OFFSETS:
                if spec.color == 'red' or (spec.color == 'green' and offset == (0., 0.)):
                    continue
                dx, dy = offset
                cosine, sine = math.cos(spec.yaw), math.sin(spec.yaw)
                target = (spec.xyz[0] + cosine*dx - sine*dy, spec.xyz[1] + sine*dx + cosine*dy,
                          spec.floor_z_m + .025 + HEIGHT/2)
                trace.clear()
                set_cylinder(gz, target)
                samples, settled = trace.settled(spec, target)
                row = test_result(spec, offset, samples, settled)
                test_log['trials'].append(row)
                output.write_text(json.dumps(test_log, indent=2) + '\n')
                print(json.dumps(row), flush=True)
                if not row['contained']:
                    raise RuntimeError(f'The cylinder escaped or failed to settle in {spec.name}.')
        trace.clear()
        set_cylinder(gz, pick.xyz)
        trace.settled(target=pick.xyz)
        measured = read_poses(gz, names)
        after = moveit_scene(node)
        if after.world != scene.world or controller_states(node) != controls:
            raise RuntimeError('The shared MoveIt scene or controller states changed during the tests.')
        newest = dict(zip(after.robot_state.joint_state.name, after.robot_state.joint_state.position))
        if max(abs(newest[n]-joints[n]) for n in ARM+GRIPPER) > .001:
            raise RuntimeError('Robot feedback changed during the cylinder-only tests.')
        for spec in specs:
            verify_pose(spec.name, measured[spec.name], spec.xyz, spec.yaw)
        test_log['pick_pose_restored'] = True
    finally:
        if trace is not None:
            trace.close()
        output.write_text(json.dumps(test_log, indent=2) + '\n')
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--execute-drop-tests', action='store_true', required=True)
    parser.add_argument('--output', type=Path, required=True)
    args = parser.parse_args()
    run(args.output)
