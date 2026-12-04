#!/usr/bin/env python3
"""Generate and check a timed Gazebo pick preview for a measured cube pose."""

import argparse
from collections import Counter
from copy import deepcopy
import json
import math
from pathlib import Path
import sys

import numpy as np
import rclpy
from geometry_msgs.msg import Pose
from moveit.core.collision_detection import CollisionRequest, CollisionResult
from moveit.core.planning_scene import PlanningScene
from moveit_msgs.action import MoveGroup
from moveit_msgs.msg import (
    AttachedCollisionObject, CollisionObject, Constraints, JointConstraint,
    MotionPlanResponse,
)
from rclpy.duration import Duration
from rclpy.serialization import deserialize_message
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint

if __package__:
    from . import held_cube_lift as held
    from .reset_pick_start import ARM, GRIPPER, ResetPickStart
    from .run_saved_pick import DATA
    from .validate_local_grasps import box_separation, origin, pose_transform, vector
else:
    import held_cube_lift as held
    from reset_pick_start import ARM, GRIPPER, ResetPickStart
    from run_saved_pick import DATA
    from validate_local_grasps import box_separation, origin, pose_transform, vector


def joint_values(state):
    return dict(zip(state.joint_state.name, state.joint_state.position, strict=True))


def state_at(state, arm, gripper=None):
    result = deepcopy(state)
    values = dict(zip(ARM, arm, strict=True))
    if gripper is not None:
        values.update(gripper)
    joints = result.joint_state
    for name, position in values.items():
        joints.position[joints.name.index(name)] = float(position)
    return result


def local_scene(snapshot, model, *, carrying=False):
    local = PlanningScene(model)
    for obj in snapshot.world.collision_objects:
        if not carrying or obj.id != held.CUBE_ID:
            local.apply_collision_object(deepcopy(obj))
    acm = snapshot.allowed_collision_matrix
    for name, row in zip(acm.entry_names, acm.entry_values, strict=True):
        for other, allowed in zip(acm.entry_names, row.enabled, strict=True):
            local.allowed_collision_matrix.set_entry(name, other, bool(allowed))
    return local


def clear(local, state):
    local.set_current_state(state)
    result = CollisionResult()
    local.check_collision(CollisionRequest(), result)
    return not result.collision


def hermite(left, right, left_slope, right_slope, progress):
    """Evaluate a cubic segment and its derivative in normalized time."""
    offset = right - left
    c2 = 3*offset - 2*left_slope - right_slope
    c3 = -2*offset + left_slope + right_slope
    position = left + progress*(left_slope + progress*(c2 + progress*c3))
    derivative = left_slope + progress*(2*c2 + progress*3*c3)
    return position, derivative


def timed_path(knots, names, seconds):
    """Fit a smooth path through uniform geometric samples and time it."""
    positions = np.asarray(knots)
    slopes = np.empty_like(positions)
    slopes[1:-1] = (positions[2:] - positions[:-2]) / 2
    slopes[0], slopes[-1] = positions[1] - positions[0], positions[-1] - positions[-2]
    trajectory = JointTrajectory(joint_names=names)
    segments = len(positions) - 1
    for time in np.linspace(0, seconds, math.ceil(seconds / .05) + 1):
        u = time / seconds
        progress = u**3 * (10 + u*(-15 + 6*u)) * segments
        index = min(int(progress), segments - 1)
        pos, slope = hermite(positions[index], positions[index+1],
                             slopes[index], slopes[index+1], progress-index)
        rate = 30*u*u*(1-u)**2 * segments / seconds
        trajectory.points.append(JointTrajectoryPoint(
            positions=pos.tolist(),
            velocities=(rate*slope).tolist(),
            time_from_start=Duration(nanoseconds=round(time*1e9)).to_msg()))
    return trajectory


def time_seconds(point):
    return point.time_from_start.sec + 1e-9*point.time_from_start.nanosec


def interpolation_segments(trajectory):
    for left, right in zip(trajectory.points, trajectory.points[1:]):
        dt = time_seconds(right) - time_seconds(left)
        if not math.isfinite(dt) or dt <= 0:
            raise RuntimeError('Trajectory timestamps must increase')
        qa, qb = np.array(left.positions), np.array(right.positions)
        va, vb = np.array(left.velocities)*dt, np.array(right.velocities)*dt
        dq = qb - qa
        if left.accelerations and right.accelerations:
            aa, ab = np.array(left.accelerations)*dt**2, np.array(right.accelerations)*dt**2
            coeff = [qa, va, aa/2, 10*dq-6*va-4*vb-1.5*aa+.5*ab,
                     -15*dq+8*va+7*vb+1.5*aa-ab, 6*dq-3*va-3*vb-.5*aa+.5*ab]
        else:
            coeff = [qa, va, 3*dq-2*va-vb, -2*dq+va+vb]
        yield dt, coeff


def motion_peaks(trajectory):
    """Compute interpolated velocity and acceleration extrema between waypoints."""
    peaks = [0., 0.]
    for dt, coeff in interpolation_segments(trajectory):
        if not np.isfinite(coeff).all():
            raise RuntimeError('Trajectory contains non-finite motion data')
        for order in (1, 2):
            values = np.polynomial.polynomial.polyder(coeff, m=order) / dt**order
            for joint in values.T:
                roots = np.polynomial.polynomial.polyroots(np.polynomial.polynomial.polyder(joint))
                extrema = [0., 1., *(float(root.real) for root in roots if root.imag == 0 and 0 < root.real < 1)]
                peak = max(abs(np.polynomial.polynomial.polyval(extrema, joint)))
                peaks[order - 1] = max(peaks[order - 1], peak)
    return peaks


def replay(trajectory, inspect, max_velocity, max_acceleration, sample_period=.02):
    """Check sampled cubic or quintic interpolation, including motion limits."""
    count = 0
    inspect(np.array(trajectory.points[0].positions))
    for dt, coeff in interpolation_segments(trajectory):
        velocity = np.polynomial.polynomial.polyder(coeff) / dt
        acceleration = np.polynomial.polynomial.polyder(velocity) / dt
        for u in np.linspace(0, 1, max(4, math.ceil(dt / sample_period)) + 1):
            if (np.max(abs(np.polynomial.polynomial.polyval(u, velocity))) > max_velocity or
                    np.max(abs(np.polynomial.polynomial.polyval(u, acceleration))) > max_acceleration):
                raise RuntimeError('Timed path exceeds checked velocity or acceleration limits')
            inspect(np.polynomial.polynomial.polyval(u, coeff))
            count += 1
    return count + 1


def finger_gaps(kin, state, cube):
    transforms = kin.transforms(joint_values(state))
    distances = []
    for name in ('finger_1', 'finger_2'):
        collision = kin.model.find(f"link[@name='{name}']/collision")
        box = transforms[name] @ origin(collision.find('origin'))
        half = vector(collision.find('geometry/box').get('size')) / 2
        distances.append(box_separation(box, half, cube, np.full(3, .01)))
    return distances


def attach_to_grasp(cube, tool_pose):
    inverse_tool = Pose()
    q = tool_pose.orientation
    inverse_tool.orientation.x, inverse_tool.orientation.y = -q.x, -q.y
    inverse_tool.orientation.z, inverse_tool.orientation.w = -q.z, q.w
    offset = np.linalg.solve(pose_transform(tool_pose), pose_transform(cube.pose))
    _, rotation = held.composed_pose(inverse_tool, cube.pose)
    obj = deepcopy(cube)
    obj.header.frame_id = held.TOOL_LINK
    obj.operation = CollisionObject.ADD
    obj.pose.position.x, obj.pose.position.y, obj.pose.position.z = offset[:3, 3].tolist()
    (obj.pose.orientation.x, obj.pose.orientation.y,
     obj.pose.orientation.z, obj.pose.orientation.w) = rotation
    return AttachedCollisionObject(
        link_name=held.TOOL_LINK, object=obj, touch_links=['finger_1', 'finger_2']), offset


def plan_initial_lift(snapshot, model, kin, tool, measured, upper_limits):
    """Plan the first 5 mm from the supplied grasp state and measured cube pose."""
    state = snapshot.robot_state
    values = joint_values(state)
    arm = np.array([values[name] for name in ARM])
    position, direction, _, _ = kin.fk(arm)
    cube = deepcopy(next(obj for obj in snapshot.world.collision_objects
                         if obj.id == held.CUBE_ID))
    held._check_box(cube, held.CUBE_SIZE)
    cube.pose = measured[held.CUBE_ID]
    attached, relation = attach_to_grasp(cube, tool)
    carrying = local_scene(snapshot, model, carrying=True)
    knots = [arm]
    for height in np.linspace(.00025, .005, 20):
        target = position + [0, 0, height]
        joints = kin.solve(target, direction, knots[-1], 100)
        if (np.linalg.norm(kin.fk(joints)[0]-target) > .00015 or
                max(abs(joints-knots[-1])) > .04):
            raise RuntimeError('Initial lift IK missed the target or changed branches')
        knots.append(joints)
    trajectory = timed_path(knots, ARM, 8.)

    def check_carrying(q):
        sample = state_at(state, q)
        sample.attached_collision_objects = [attached]
        carrying.set_current_state(sample)
        tool_tf = pose_transform(carrying.current_state.get_pose(held.TOOL_LINK))
        gap = held.cube_clearance(tool_tf @ relation, measured[held.SUPPORT_ID])
        # The cube starts in contact with the support while separation begins.
        carrying.allowed_collision_matrix.set_entry(held.CUBE_ID, held.SUPPORT_ID, gap < .00015)
        if (gap < -.00015 or not clear(carrying, sample) or
                np.any(q < kin.low-1e-7) or np.any(q > upper_limits+1e-7) or
                np.linalg.norm(tool_tf[:2, 3]-position[:2]) > .0002):
            raise RuntimeError('Timed initial lift failed collision or alignment checks')

    count = replay(trajectory, check_carrying, .07, .25)
    return trajectory, count, attached


def plan_transit(node, snapshot, cube, target, inspect, max_attempts=3):
    goal = MoveGroup.Goal()
    goal.planning_options.plan_only = True
    diff = goal.planning_options.planning_scene_diff
    diff.is_diff = diff.robot_state.is_diff = True
    obj = deepcopy(cube)
    obj.operation = CollisionObject.ADD
    diff.world.collision_objects = [obj]
    request = goal.request
    request.group_name, request.pipeline_id = 'arm', 'ompl'
    request.start_state = snapshot.robot_state
    request.allowed_planning_time, request.num_planning_attempts = 5., 2
    request.max_velocity_scaling_factor = .2
    request.max_acceleration_scaling_factor = .4
    request.goal_constraints = [Constraints(joint_constraints=[
        JointConstraint(joint_name=name, position=float(position),
                        tolerance_above=.0004, tolerance_below=.0004, weight=1.)
        for name, position in zip(ARM, target, strict=True)
    ])]
    reason = 'MoveIt found no transit path'
    for _ in range(max_attempts):
        result = node.action(MoveGroup, '/move_action', goal).result
        if result.executed_trajectory.joint_trajectory.points:
            raise RuntimeError('Planning-only request unexpectedly reported execution')
        trajectory = result.planned_trajectory.joint_trajectory
        if result.error_code.val != 1 or trajectory.joint_names != ARM or not trajectory.points:
            continue
        end = np.array(trajectory.points[-1].positions)
        if max(abs(end-target)) > .0005:
            continue
        try:
            count = replay(trajectory, inspect, .5, 1.)
            for junction in np.linspace(end, target, 5):
                inspect(junction)
            return trajectory, count + 5
        except RuntimeError as error:
            reason = str(error)
    raise RuntimeError(f'Transit failed validation: {reason}')


def grasp_candidates(kin, center, cube_transform, seed, current):
    """Try jaw axes from all four side faces, closest to the known grasp first."""
    reference = kin.fk(seed, True)[4]
    faces = [(f'{label}{name}', sign*cube_transform[:3, i])
             for i, name in enumerate(('X', 'Y')) for sign, label in ((1, '+'), (-1, '-'))]
    faces.sort(key=lambda item: -(item[1] @ reference))
    headings = (0., -1.5, 1.5, -3., 3., -5., 5., -7.5, 7.5, -10., 10.,
                -12.5, 12.5, -15., 15., -18., 18.)
    for face, normal in faces:
        if abs(normal[2]) > .01:
            continue
        yaw = math.atan2(normal[1], normal[0])
        for heading in headings:
            angle = yaw + math.radians(heading)
            axis = np.array([math.cos(angle), math.sin(angle), 0.])
            solutions = []
            for start in (seed, current, np.zeros_like(seed)):
                arm = kin.solve(center, None, start, 75, closing_axis=axis)
                pose, _, _, _, closing, _ = kin.fk(arm, True)
                if (np.linalg.norm(pose-center) > .00015 or
                        closing @ axis < math.cos(math.radians(1)) or
                        any(np.max(abs(arm-other)) < .001 for other in solutions)):
                    continue
                solutions.append(arm)
                yield face, heading, axis, arm


def first_contact_gap(kin, base, grasp, cube, goal):
    """Estimate the second finger's gap when the first reaches the cube."""
    start = joint_values(base)
    lower, upper = 0., 1.
    for _ in range(14):
        fraction = (lower + upper) / 2
        fingers = {name: start[name] + fraction*(goal[name]-start[name])
                   for name in GRIPPER}
        gaps = finger_gaps(kin, state_at(base, grasp, fingers), cube)
        if min(gaps) <= 0:
            upper = fraction
        else:
            lower = fraction
    fingers = {name: start[name] + upper*(goal[name]-start[name]) for name in GRIPPER}
    return max(0., max(finger_gaps(kin, state_at(base, grasp, fingers), cube)))


def choose_balanced_grasp(kin, base, grasp, axis, cube, gripper_positions):
    """Choose shallow, balanced contact in the collision model.

    This checks geometry only. Runtime closure must still confirm the cube
    stayed put before any lift is attempted.
    """
    nominal = .266
    min_overlap = .00002
    max_overlap = .00025
    target_overlap = .00010
    position = kin.fk(grasp)[0]
    for offset in (0., .0001, -.0001, .0002, -.0002, .0003, -.0003):
        target = position + offset*axis
        arm = grasp if offset == 0. else kin.solve(
            target, None, grasp, 75, closing_axis=axis)
        actual, _, _, _, closing, _ = kin.fk(arm, True)
        if (np.linalg.norm(actual-target) > .00003 or
                closing @ axis < math.cos(math.radians(1))):
            continue
        candidates = []
        for opening in (nominal, *np.linspace(.240, .340, 101)):
            goal = gripper_positions(float(opening))
            state = state_at(base, arm, goal)
            gaps = finger_gaps(kin, state, cube)
            overlaps = [-gap for gap in gaps]
            if min(overlaps) >= min_overlap and max(overlaps) <= max_overlap:
                score = max(abs(overlap-target_overlap) for overlap in overlaps)
                score += abs(overlaps[0]-overlaps[1])
                candidates.append((score, float(opening), state, gaps, goal))
        for _, opening, state, gaps, goal in sorted(candidates, key=lambda item: item[0])[:4]:
            lead = first_contact_gap(kin, base, arm, cube, goal)
            if lead <= .00012:
                return arm, opening, state, gaps, lead
    raise RuntimeError('No closing target brought both fingers into contact together')


def plan_descent(kin, center, axis, grasp, tilt, inspect_open):
    """Check a vertical or angled descent with 40 mm of vertical clearance."""
    direction = np.array([-axis[1], axis[0], 0.]) * math.tan(math.radians(tilt))
    direction[2] = 1.
    approach = [grasp]
    for height in np.linspace(.0005, .04, 80):
        target = center + height*direction
        arm = kin.solve(target, None, approach[-1], 100, closing_axis=axis)
        position, _, _, _, closing, _ = kin.fk(arm, True)
        if (np.linalg.norm(position-target) > .00015 or
                closing @ axis < math.cos(math.radians(1)) or
                max(abs(arm-approach[-1])) > .04):
            raise RuntimeError('No suitable pose along the approach')
        approach.append(arm)
    descent = timed_path(approach[::-1], ARM, 18.)

    def inspect(arm):
        inspect_open(arm, descent=True)
        position = kin.fk(arm)[0]
        height = position[2] - center[2]
        expected = center + height*direction
        if (height < -.0002 or height > .0402 or
                np.linalg.norm(position[:2]-expected[:2]) > .0002):
            raise RuntimeError('Timed descent departs from the checked approach line')

    return descent, replay(descent, inspect, .07, .25)


def plan_pick(node, scene, measured, seed, gripper_positions):
    snapshot = deepcopy(scene)
    base = snapshot.robot_state
    model, kin = held.load_models(node.call, base)
    start = joint_values(base)
    if max(abs(start[name]) for name in GRIPPER) > .01:
        raise RuntimeError('Planning requires an open gripper')
    if (base.attached_collision_objects or snapshot.world.octomap.octomap.data or
            snapshot.allowed_collision_matrix.default_entry_names or
            any(p.padding != 0 for p in snapshot.link_padding) or
            any(s.scale != 1 for s in snapshot.link_scale)):
        raise RuntimeError('Unsupported collision scene for the measured pick')

    objects = {obj.id: obj for obj in snapshot.world.collision_objects}
    cube, support = objects[held.CUBE_ID], objects[held.SUPPORT_ID]
    held._check_box(cube, held.CUBE_SIZE)
    held._check_box(support, held.SUPPORT_SIZE)
    actual_support = pose_transform(measured[held.SUPPORT_ID])
    if not np.allclose(actual_support, pose_transform(support.pose), atol=.0001):
        raise RuntimeError('Gazebo support differs from MoveIt')
    cube.pose = deepcopy(measured[held.CUBE_ID])
    cube_tf = pose_transform(cube.pose)
    center = cube_tf[:3, 3]
    footprint = abs(center[:2] - actual_support[:2, 3]) + abs(cube_tf[:2, :3]) @ np.full(3, .01)
    if (abs(held.cube_clearance(cube_tf, measured[held.SUPPORT_ID])) > .00015 or
            np.any(footprint > np.asarray(held.SUPPORT_SIZE[:2]) / 2)):
        raise RuntimeError('The cube must sit fully on the pickup support')

    local = local_scene(snapshot, model)
    current = np.array([start[name] for name in ARM])
    upper_limits = kin.high.copy()
    approach_limits = upper_limits.copy()
    approach_limits[1] = min(approach_limits[1], math.radians(42))
    # Leave space for cubic interpolation between IK waypoints.
    kin.high[1] = approach_limits[1] - math.radians(.04)

    def inspect_open(arm, *, descent=False):
        if (np.any(arm < kin.low-1e-7) or
                np.any(arm > (approach_limits if descent else upper_limits)+1e-7)):
            raise RuntimeError('Arm exceeds joint limits')
        if not clear(local, state_at(base, arm)):
            raise RuntimeError('Open gripper path collides')
    reasons = Counter()
    for face, heading, axis, grasp in grasp_candidates(kin, center, cube_tf, seed, current):
        try:
            grasp, opening, closed_state, gaps, contact_lead = choose_balanced_grasp(
                kin, base, grasp, axis, cube_tf, gripper_positions)
            grasp_target = kin.fk(grasp)[0]
            inspect_open(grasp, descent=True)
            closure = local_scene(snapshot, model)
            for finger in ('finger_1', 'finger_2'):
                closure.allowed_collision_matrix.set_entry(finger, held.CUBE_ID, True)
            gripper_start = [start[name] for name in GRIPPER]
            gripper_end = [gripper_positions(opening)[name] for name in GRIPPER]
            close = timed_path([gripper_start, gripper_end], GRIPPER, 4.)

            def check_closing(q):
                state = state_at(base, grasp, dict(zip(GRIPPER, q, strict=True)))
                gaps = finger_gaps(kin, state, cube_tf)
                if not clear(closure, state) or min(gaps) < -.001:
                    raise RuntimeError('Closing gripper collides or penetrates too far')
                if min(gaps) <= 0. and max(gaps) > .0002:
                    raise RuntimeError('One finger touches before the other is close enough')

            closure_count = replay(close, check_closing, .5, 1.)
            tool = held.read_tool_pose(node.call, closed_state)
            raised_snapshot = deepcopy(snapshot)
            raised_snapshot.robot_state = closed_state
            first_lift, first_count, attached = plan_initial_lift(
                raised_snapshot, model, kin, tool, measured, approach_limits)
            raised_snapshot.robot_state = state_at(
                closed_state, first_lift.points[-1].positions)
            raised_tool = held.read_tool_pose(node.call, raised_snapshot.robot_state)
            raised_layout = deepcopy(measured)
            p, q = held.composed_pose(raised_tool, attached.object.pose)
            raised_cube = raised_layout[held.CUBE_ID]
            raised_cube.position.x, raised_cube.position.y, raised_cube.position.z = p
            (raised_cube.orientation.x, raised_cube.orientation.y,
             raised_cube.orientation.z, raised_cube.orientation.w) = q
            extra_lift, clearance = held.plan_vertical_move(
                raised_snapshot, model, kin, raised_tool, raised_layout, .02)
        except RuntimeError as error:
            reasons[str(error)] += 1
            continue

        for tilt in (0., -8., 8., -15., 15.):
            try:
                descent, descent_count = plan_descent(
                    kin, grasp_target, axis, grasp, tilt, inspect_open)
                target = np.array(descent.points[0].positions)
                transit, transit_count = plan_transit(node, snapshot, cube, target, inspect_open)
            except RuntimeError as error:
                reasons[str(error)] += 1
                continue
            return {
                'cube_xyz_m': center.tolist(),
                'cube_xyzw': [cube.pose.orientation.x, cube.pose.orientation.y,
                              cube.pose.orientation.z, cube.pose.orientation.w],
                'grasp_face': face,
                'grasp_yaw_adjustment_deg': heading,
                'approach_tilt_deg': tilt,
                'gripper_contact_opening': opening,
                'finger_gaps_m': gaps,
                'contact_prediction': 'collision_geometry_only',
                'grasp_xyz_m': grasp_target.tolist(),
                'first_contact_lead_m': contact_lead,
                'min_extra_lift_clearance_m': clearance,
                'checked_samples': {'transit': transit_count, 'descent': descent_count,
                                    'close': closure_count, 'initial_lift': first_count},
                'stages': {'transit': transit, 'descent': descent, 'close': close,
                           'initial_lift': first_lift, 'extra_lift': extra_lift},
            }
    detail = ' | '.join(f'{reason} ({count})' for reason, count in reasons.most_common(5))
    raise RuntimeError('No valid measured-pose pick found. ' +
                       (detail or 'No grasp pose met the joint and orientation limits.'))


def trajectory_record(trajectory):
    return {'joint_names': list(trajectory.joint_names), 'points': [
        {'time_s': time_seconds(point), 'positions_rad': list(point.positions),
         'velocities_rad_s': list(point.velocities),
         'accelerations_rad_s2': list(point.accelerations)}
        for point in trajectory.points
    ]}


def load_pick_inputs():
    """Load the known grasp as an IK seed and the four-bar joint model."""
    sys.path.insert(0, str(held.SRC / 'six_dof_robot_description/scripts'))
    from gripper_fourbar import joint_positions

    saved = deserialize_message((DATA / 'descent_plan.cdr').read_bytes(), MotionPlanResponse)
    return np.array(saved.trajectory.joint_trajectory.points[-1].positions), joint_positions


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--offset-mm', nargs=2, type=float, default=[0., 0.],
                        metavar=('X', 'Y'), help='Preview an XY offset in the world frame')
    parser.add_argument('--output', type=Path, required=True, help='New JSON preview file')
    args = parser.parse_args()
    if not all(math.isfinite(value) for value in args.offset_mm):
        parser.error('Offsets must be finite')
    if args.output.exists():
        parser.error('Output already exists')
    rclpy.init(args=['--ros-args', '--disable-external-lib-logs', '--disable-rosout-logs'])
    node = ResetPickStart('plan_measured_pick')
    try:
        seed, joint_positions = load_pick_inputs()
        snapshot = node.scene()
        measured = held.read_gazebo_poses()
        measured[held.CUBE_ID].position.x += args.offset_mm[0] * .001
        measured[held.CUBE_ID].position.y += args.offset_mm[1] * .001
        plan = plan_pick(node, snapshot, measured, seed, joint_positions)
        after = node.scene()
        first, last = joint_values(snapshot.robot_state), joint_values(after.robot_state)
        if (after.world != snapshot.world or
                after.allowed_collision_matrix != snapshot.allowed_collision_matrix or
                after.robot_state.attached_collision_objects != snapshot.robot_state.attached_collision_objects or
                max(abs(first[name]-last[name]) for name in ARM + GRIPPER) > .001):
            raise RuntimeError('The live scene or robot state changed during planning')
        with args.output.open('x') as report:
            records = {key: trajectory_record(value) for key, value in plan['stages'].items()}
            json.dump({'planning_only': True, 'world_xy_offset_mm': args.offset_mm,
                       **plan, 'stages': records}, report, indent=2, allow_nan=False)
        print(f'Timed pick preview saved to {args.output}')
        print('Stage durations in seconds', {
            key: round(time_seconds(value.points[-1]), 3) for key, value in plan['stages'].items()
        })
        return 0
    except (RuntimeError, TimeoutError, ValueError, OSError, KeyError) as error:
        node.get_logger().error(str(error))
        return 1
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    raise SystemExit(main())
