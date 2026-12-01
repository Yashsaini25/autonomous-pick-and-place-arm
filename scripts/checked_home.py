"""Open the unloaded gripper and perform a checked return on user request."""

from copy import deepcopy
from collections import deque
import math
import sys
import threading
import time

import numpy as np
import rclpy
from action_msgs.msg import GoalStatus
from control_msgs.action import FollowJointTrajectory
from gz.msgs.pose_v_pb2 import Pose_V
from gz.transport import Node as GazeboNode
from moveit_msgs.action import MoveGroup
from moveit_msgs.msg import Constraints, JointConstraint, MotionPlanResponse
from rclpy.action import ActionClient
from rclpy.qos import qos_profile_sensor_data
from rclpy.serialization import deserialize_message
from sensor_msgs.msg import JointState

from sorting_layout import ROOT
from restore_cylinder_scene import available_memory
sys.path.insert(0, str(ROOT / 'experiments/yaw_sweep'))
sys.path.insert(0, str(ROOT / 'src/robot_arm_control'))
from restore_scene import read_poses
from robot_arm_control import plan_measured_pick as p
from robot_arm_control import reset_pick_start as reset
from robot_arm_control import run_saved_pick as saved
from robot_arm_control.planning_ground import ground_object, same_ground
from sim_probe import gazebo_models


def require(condition, message):
    if not condition:
        raise RuntimeError(message)


class WorldWatch:
    topic = '/world/empty/pose/info'

    def __init__(self):
        self.gz = GazeboNode()
        self.names = gazebo_models(self.gz) - {'robotic_arm', 'ground_plane', 'sun'}
        self.reference = read_poses(self.gz, self.names) if self.names else {}
        self.lock = threading.Lock()
        self.last = time.monotonic()
        self.failure = None
        require(self.gz.subscribe(Pose_V, self.topic, self.observe),
                'Could not monitor Gazebo poses. Check the server log.')

    @staticmethod
    def xyz(pose):
        return pose.position.x, pose.position.y, pose.position.z

    def observe(self, message):
        poses = {pose.name: pose for pose in message.pose if pose.name in self.names}
        if poses.keys() != self.names:
            return
        with self.lock:
            self.last = time.monotonic()
            for name, pose in poses.items():
                if math.dist(self.xyz(pose), self.xyz(self.reference[name])) > .0001:
                    self.failure = f'{name} moved more than 0.1 mm. Inspect the scene before retrying.'
                observed, original = pose.orientation, self.reference[name].orientation
                dot = abs(sum(getattr(observed, key)*getattr(original, key) for key in 'xyzw'))
                if 2 * math.acos(min(1., dot)) > .002:
                    self.failure = f'{name} rotated while homing. Inspect the scene before retrying.'

    def check(self):
        available_memory()
        with self.lock:
            require(self.failure is None, self.failure)
            require(time.monotonic() - self.last < 2., 'Gazebo pose feedback stopped. Check the server log.')

    def close(self):
        self.gz.unsubscribe(self.topic)


def arm_positions(state):
    v = p.joint_values(state)
    return np.array([v[name] for name in p.ARM])


def same_scene(before, after):
    require(before.world == after.world and before.allowed_collision_matrix == after.allowed_collision_matrix
            and before.link_padding == after.link_padding and before.link_scale == after.link_scale
            and not after.robot_state.attached_collision_objects,
            'The shared scene changed during validation. Check it before retrying.')


def validated(snapshot, model, kin, path, names, start, vertical=False):
    require(path.joint_names == names and len(path.points) >= 2,
            'Trajectory joints do not match the intended controller.')
    require(max(abs(start - path.points[0].positions)) <= .001,
            'Live joints differ from the trajectory start by more than 0.001 rad. Replan.')
    local = p.local_scene(snapshot, model)
    origin = kin.fk(start)[0] if vertical else None
    height = 0.
    is_arm = names == p.ARM
    def inspect(q):
        nonlocal height
        if is_arm:
            require(np.all(q >= kin.low-1e-7) and np.all(q <= kin.high+1e-7),
                    'Return exceeds a joint limit. Check the current robot pose.')
            require(kin.low[0]+math.radians(1.) < q[0] < kin.high[0]-math.radians(1.),
                    'Return reaches within 1 degree of the joint 1 limit.')
            if vertical:
                point = kin.fk(q)[0] - origin
                require(np.linalg.norm(point[:2]) <= .0002 and point[2] >= height-.000005,
                        'The 40 mm rise fails the vertical-clearance check. Review the scene.')
                height = max(height, point[2])
            state = p.state_at(snapshot.robot_state, q)
        else:
            state = p.state_at(snapshot.robot_state, arm_positions(snapshot.robot_state),
                               dict(zip(names, q, strict=True)))
        require(p.clear(local, state), 'The exact trajectory collides. Inspect the shared scene and replan.')
    for q in np.linspace(start, path.points[0].positions, 8):
        inspect(q)
    p.replay(path, inspect, .5, 1.)
    if is_arm:
        step = max(max(abs(a-b) for a, b in zip(left.positions, right.positions, strict=True))
                   for left, right in zip(path.points, path.points[1:]))
        require(step <= .01000001, f'Joint waypoint step {step:.5f} rad is too large. Replan.')
        if vertical:
            require(abs(height - .04) <= .0002, 'The staged rise did not reach 40 mm.')
        print(f'Exact arm path validated. Max step {step:.6f} rad, duration '
              f'{p.time_seconds(path.points[-1]):.3f} s.')


def execute(node, path, watch, held_arm=None):
    is_arm = path.joint_names == p.ARM
    controller = 'arm_controller' if is_arm else 'gripper_controller'
    client = ActionClient(node, FollowJointTrajectory, f'/{controller}/follow_joint_trajectory')
    joint_feed = deque(maxlen=1)
    def observe_arm(sample):
        if all(key in sample.name for key in p.ARM):
            joint_feed.append((time.monotonic(), sample))
            values = dict(zip(sample.name, sample.position))
            if abs(values['joint_1']) >= 1.5708-math.radians(1.):
                errors.append('Joint 1 reached within 1 degree of its URDF limit.')

    sub = node.create_subscription(JointState, '/joint_states', observe_arm, qos_profile_sensor_data)
    last = time.monotonic()
    feedback_count = 0
    peak = 0.
    errors = []
    def feedback(message):
        nonlocal last, peak, feedback_count
        sample = message.feedback
        last = time.monotonic()
        feedback_count += 1
        if sample.joint_names != path.joint_names or len(sample.error.positions) != len(path.joint_names):
            errors.append('Controller feedback lacks the expected joint errors.')
        elif not all(map(math.isfinite, sample.error.positions)):
            errors.append('Controller feedback contains invalid joint errors.')
        else:
            peak = max(peak, max(abs(x) for x in sample.error.positions))
            if is_arm and peak > .02:
                errors.append(f'Arm tracking error {peak:.6f} rad exceeded 0.02 rad.')
    handle = None
    try:
        require(client.wait_for_server(timeout_sec=4.), f'{controller} is unavailable. Run status.sh.')
        watch.check()
        sent = client.send_goal_async(FollowJointTrajectory.Goal(trajectory=path),
                                     feedback_callback=feedback)
        rclpy.spin_until_future_complete(node, sent, timeout_sec=5.)
        require(sent.done() and sent.result() is not None, f'{controller} goal acknowledgement timed out.')
        handle = sent.result()
        require(handle.accepted, f'{controller} rejected its goal.')
        result = handle.get_result_async()
        last = time.monotonic()
        begun = last
        deadline = last + max(30., p.time_seconds(path.points[-1])*12)
        while not result.done():
            rclpy.spin_once(node, timeout_sec=.05)
            watch.check()
            require(not errors, f'{errors[0]} Keep the arm still and inspect controller logs.' if errors else '')
            require(time.monotonic() - last <= 1., f'{controller} stopped sending feedback. Check ROS status.')
            require(time.monotonic() < deadline, f'{controller} exceeded the allotted wall time.')
            if held_arm is not None:
                if joint_feed:
                    stamp, sample = joint_feed[-1]
                    values = dict(zip(sample.name, sample.position))
                    moved = max(abs(values[n]-q) for n, q in zip(p.ARM, held_arm, strict=True))
                    require(moved <= .02, 'The arm moved during gripper opening. Inspect the scene and controller.')
                else:
                    stamp = begun
                require(time.monotonic() - stamp <= 1.,
                        'Arm joint feedback stopped during opening. Check the joint state broadcaster.')
        require(not errors and feedback_count > 0 and result.result().status == GoalStatus.STATUS_SUCCEEDED and
                result.result().result.error_code == 0,
                f'{controller} did not report a clean completion. Check its log.')
        watch.check()
        print(f'{controller} finished. Peak feedback error {peak:.6f} rad.')
    except BaseException:
        if handle is not None and handle.accepted:
            future = handle.cancel_goal_async()
            rclpy.spin_until_future_complete(node, future, timeout_sec=3.)
            print(f'Asked {controller} to cancel. Acknowledgement: {future.done()}.')
        raise
    finally:
        node.destroy_subscription(sub)
        client.destroy()


def transit(node, snapshot):
    goal = MoveGroup.Goal()
    goal.planning_options.plan_only = True
    req = goal.request
    req.group_name, req.pipeline_id = 'arm', 'ompl'
    req.start_state = snapshot.robot_state
    req.start_state.is_diff = False
    req.allowed_planning_time, req.num_planning_attempts = 8., 3
    req.max_velocity_scaling_factor, req.max_acceleration_scaling_factor = .2, .4
    req.goal_constraints = [Constraints(joint_constraints=[
        JointConstraint(joint_name=name, position=q, tolerance_above=.001,
                        tolerance_below=.001, weight=1.)
        for name, q in zip(p.ARM, reset.INITIAL, strict=True)])]
    response = node.action(MoveGroup, '/move_action', goal, timeout=20.)
    out = response.result
    path = out.planned_trajectory.joint_trajectory
    require(not out.executed_trajectory.joint_trajectory.points,
            'MoveIt reported execution for a plan-only goal. Inspect MoveIt immediately.')
    require(out.error_code.val == 1 and path.joint_names == p.ARM and len(path.points) >= 2
            and max(abs(np.asarray(path.points[-1].positions) - reset.INITIAL)) <= .001,
            f'MoveIt could not plan the return, code {out.error_code.val}. Review the scene.')
    return path


def rise(kin, start):
    origin, direction, *_ = kin.fk(start)
    points = [start]
    for z in np.linspace(.0005, .04, 80):
        target = origin + [0, 0, z]
        q = kin.solve(target, direction, points[-1], 100)
        require(np.linalg.norm(kin.fk(q)[0] - target) <= .00015,
                'Could not find the 40 mm vertical rise. Check for an obstruction.')
        points.append(q)
    return p.timed_path(points, p.ARM, 11.)


def run(node, watch):
    before = node.scene()
    require(not before.robot_state.attached_collision_objects,
            'An object is attached in MoveIt. Release it under a separate approved procedure.')
    ground = ground_object()
    require(any(item.id == ground.id and same_ground(item, ground)
                for item in before.world.collision_objects),
            'The standard ground is missing or different in MoveIt. Verify the scene before returning.')
    model, kin = p.held.load_models(node.call, before.robot_state)
    _, jaw = p.load_pick_inputs()
    joints = p.joint_values(before.robot_state)
    q_open = np.array([joints[n] for n in p.GRIPPER])
    if max(abs(q_open)) > .002:
        path = p.timed_path([q_open, [jaw(1.)[n] for n in p.GRIPPER]], p.GRIPPER, 4.)
        validated(before, model, kin, path, p.GRIPPER, q_open)
        fresh = node.scene()
        same_scene(before, fresh)
        latest = p.joint_values(fresh.robot_state)
        require(max(abs(latest[n]-joints[n]) for n in p.ARM+p.GRIPPER) <= .001,
                'Joint feedback changed after opening was validated. Replan from the live pose.')
        execute(node, path, watch, arm_positions(before.robot_state))
    reference = node.scene()
    same_scene(before, reference)
    require(max(abs(p.joint_values(reference.robot_state)[n]) for n in p.GRIPPER) <= .01,
            'The gripper did not reach its open tolerance. Check gripper feedback.')
    start = arm_positions(reference.robot_state)
    if max(abs(start-reset.INITIAL)) <= .002:
        print('The arm is already at the saved start.')
        return
    archived = deserialize_message((saved.DATA / 'pregrasp_plan.cdr').read_bytes(), MotionPlanResponse)
    pregrasp = archived.trajectory.joint_trajectory.points[-1].positions
    need_rise = max(abs(start-pregrasp)) <= .002
    if not need_rise:
        try:
            path = transit(node, deepcopy(reference))
            validated(reference, model, kin, path, p.ARM, start)
        except RuntimeError as error:
            if str(error).startswith(('Action ', 'MoveIt reported execution')):
                raise
            print(f'Direct return rejected: {error} Checking a staged rise.')
            need_rise = True
    stages = []
    if need_rise:
        up = rise(kin, start)
        validated(reference, model, kin, up, p.ARM, start, vertical=True)
        staged = deepcopy(reference)
        staged.robot_state = p.state_at(reference.robot_state, up.points[-1].positions)
        for _ in range(4):
            try:
                path = transit(node, staged)
                validated(staged, model, kin, path, p.ARM,
                          np.array(up.points[-1].positions))
                break
            except RuntimeError as error:
                if str(error).startswith(('Action ', 'MoveIt reported execution')):
                    raise
                print(f'Staged return candidate rejected: {error}')
        else:
            raise RuntimeError('No valid path after the 40 mm rise. Keep the arm still and review the scene.')
        stages.append((up, True))
    stages.append((path, False))
    for path, vertical in stages:
        current = node.scene()
        same_scene(reference, current)
        position = arm_positions(current.robot_state)
        require(max(abs(p.joint_values(current.robot_state)[n]) for n in p.GRIPPER) <= .01,
                'The gripper moved while the return was being planned.')
        validated(current, model, kin, path, p.ARM, position, vertical)
        fresh = node.scene()
        same_scene(current, fresh)
        require(max(abs(arm_positions(fresh.robot_state) - position)) <= .001,
                'The arm changed during validation. Replan from live feedback.')
        execute(node, path, watch)
        saved.wait_for_arm_to_settle(node.scene, path.points[-1].positions, 'checked return endpoint')
    final = node.scene()
    same_scene(reference, final)
    error = max(abs(arm_positions(final.robot_state)-reset.INITIAL))
    require(error <= .002, f'Saved-start error {error:.6f} rad exceeds 0.002 rad. Check controller feedback.')
    print(f'Returned to saved start. Maximum error {error:.6f} rad.')


if __name__ == '__main__':
    if sys.argv[1:] != ['--execute']:
        print('Use scripts/go_home.sh --dry-run to inspect or --execute to request motion.', file=sys.stderr)
        sys.exit(2)
    rclpy.init(args=['--ros-args', '--disable-external-lib-logs', '--disable-rosout-logs'])
    node = reset.ResetPickStart('checked_sorting_home')
    watch = None
    try:
        watch = WorldWatch()
        run(node, watch)
    except (RuntimeError, OSError, TimeoutError, ValueError, KeyboardInterrupt) as error:
        print(f'Checked return stopped: {error} Use status.sh before retrying.', file=sys.stderr)
        sys.exit(1)
    finally:
        if watch is not None:
            watch.close()
        node.destroy_node()
        rclpy.shutdown()
