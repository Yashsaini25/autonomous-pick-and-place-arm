#!/usr/bin/env python3
"""Pick the cube at its measured pose on the Gazebo pickup support."""

import argparse
import math
import time

import numpy as np
import rclpy
from action_msgs.msg import GoalStatus
from control_msgs.action import FollowJointTrajectory
from controller_manager_msgs.srv import ListControllers, ListHardwareComponents

if __package__:
    from . import held_cube_lift as held
    from .plan_measured_pick import (
        finger_gaps, joint_values, load_pick_inputs, plan_initial_lift, plan_pick,
    )
    from .reset_pick_start import ARM, GRIPPER, ResetPickStart
else:
    import held_cube_lift as held
    from plan_measured_pick import (
        finger_gaps, joint_values, load_pick_inputs, plan_initial_lift, plan_pick,
    )
    from reset_pick_start import ARM, GRIPPER, ResetPickStart


ARM_TOLERANCE = .0015
CONTACT_JOINT_TOLERANCE = .003
INITIAL_LIFT = .005
MAX_CUBE_SHIFT_DURING_CLOSURE = .00015
MAX_CUBE_ROTATION_DURING_CLOSURE = math.radians(.5)


def position(pose):
    return np.array([pose.position.x, pose.position.y, pose.position.z])


def pose_change(before, after):
    """Return translation in metres and rotation in radians."""
    old = held.pose_transform(before)
    new = held.pose_transform(after)
    cosine = (np.trace(old[:3, :3].T @ new[:3, :3]) - 1) / 2
    return np.linalg.norm(new[:3, 3]-old[:3, 3]), math.acos(np.clip(cosine, -1., 1.))


def read_stable_layout(reference, *, check_cube=True, angle_limit=.8):
    measured = held.read_gazebo_poses()
    shift, tilt = pose_change(reference[held.SUPPORT_ID], measured[held.SUPPORT_ID])
    if shift > .0001 or tilt > math.radians(.1):
        raise RuntimeError('The support moved during the pick')
    if check_cube:
        shift, tilt = pose_change(reference[held.CUBE_ID], measured[held.CUBE_ID])
        if shift > .0002 or tilt > math.radians(angle_limit):
            raise RuntimeError('The cube moved since this stage was planned')
    return measured


def require_gazebo(node):
    hardware = node.call(ListHardwareComponents, '/controller_manager/list_hardware_components',
                         ListHardwareComponents.Request())
    active = [component.name for component in hardware.component
              if component.state.label == 'active']
    if active != ['GazeboSimSystem']:
        raise RuntimeError('Expected GazeboSimSystem as the only active hardware')
    controllers = node.call(ListControllers, '/controller_manager/list_controllers',
                            ListControllers.Request())
    if not {'arm_controller', 'gripper_controller'} <= {
            controller.name for controller in controllers.controller if controller.state == 'active'}:
        raise RuntimeError('Both Gazebo trajectory controllers must be active')


def read_scene(node, baseline):
    current = node.scene()
    if (current.world != baseline.world or
            current.allowed_collision_matrix != baseline.allowed_collision_matrix or
            current.link_padding != baseline.link_padding or
            current.link_scale != baseline.link_scale or
            current.robot_state.attached_collision_objects):
        raise RuntimeError('The shared MoveIt scene changed during the pick')
    return current


def execute_stage(node, baseline, phase, path, *, gripper=False, fixed_joints=None):
    names = GRIPPER if gripper else ARM
    controller = 'gripper_controller' if gripper else 'arm_controller'
    if path.joint_names != names or not path.points:
        raise RuntimeError(f'Unexpected joints in the {phase} trajectory')
    current = joint_values(read_scene(node, baseline).robot_state)
    if max(abs(current[name]-target) for name, target in
           zip(names, path.points[0].positions, strict=True)) > ARM_TOLERANCE:
        raise RuntimeError(f'Robot moved outside the checked start for {phase}')
    if fixed_joints and max(abs(current[name]-target) for name, target in
                            fixed_joints.items()) > ARM_TOLERANCE:
        raise RuntimeError(f'The other joints moved before {phase}')

    node.get_logger().info(f'Executing {phase}')
    result = node.action(FollowJointTrajectory, f'/{controller}/follow_joint_trajectory',
                         FollowJointTrajectory.Goal(trajectory=path))
    if (result.status != GoalStatus.STATUS_SUCCEEDED or
            result.result.error_code != FollowJointTrajectory.Result.SUCCESSFUL):
        raise RuntimeError(f'{phase} failed with controller code {result.result.error_code}. '
                           f'{result.result.error_string}')

    tolerance = CONTACT_JOINT_TOLERANCE if gripper else ARM_TOLERANCE
    deadline = time.monotonic() + 4.
    in_range = False
    while time.monotonic() < deadline:
        state = read_scene(node, baseline).robot_state
        joints = joint_values(state)
        settled = max(abs(joints[name]-target) for name, target in
                      zip(names, path.points[-1].positions, strict=True)) <= tolerance
        if settled and in_range:
            return state
        in_range = settled
        time.sleep(.1)
    raise RuntimeError(f'{phase} did not settle within {tolerance} rad')


def run_pick(node):
    require_gazebo(node)
    seed, gripper_positions = load_pick_inputs()
    scene = node.scene()
    seated = held.read_gazebo_poses()
    plan = plan_pick(node, scene, seated, seed, gripper_positions)
    read_stable_layout(seated)
    require_gazebo(node)
    stages = plan['stages']
    opened = {name: joint_values(scene.robot_state)[name] for name in GRIPPER}
    execute_stage(node, scene, 'transit to pre-grasp', stages['transit'], fixed_joints=opened)
    read_stable_layout(seated)
    descent_state = execute_stage(node, scene, '40 mm descent', stages['descent'],
                                  fixed_joints=opened)
    before_close = read_stable_layout(seated)
    tool = held.read_tool_pose(node.call, descent_state)
    planned_contact = np.array(plan['grasp_xyz_m'])
    contact_offset = planned_contact - np.array(plan['cube_xyz_m'])
    expected_contact = position(before_close[held.CUBE_ID]) + contact_offset
    if np.linalg.norm(position(tool)-expected_contact) > .0004:
        raise RuntimeError('The arm did not reach the planned contact pose before closing')
    grasp_arm = {name: joint_values(descent_state)[name] for name in ARM}
    execute_stage(node, scene, 'gripper close', stages['close'],
                  gripper=True, fixed_joints=grasp_arm)

    grasped = read_stable_layout(seated, check_cube=False)
    grasp_scene = read_scene(node, scene)
    grasp_state = grasp_scene.robot_state
    tool = held.read_tool_pose(node.call, grasp_state)
    cube = grasped[held.CUBE_ID]
    cube_tf = held.pose_transform(cube)
    cube_shift, cube_rotation = pose_change(before_close[held.CUBE_ID], cube)
    if (cube_shift > MAX_CUBE_SHIFT_DURING_CLOSURE or
            cube_rotation > MAX_CUBE_ROTATION_DURING_CLOSURE or
            np.linalg.norm(position(tool)-position(cube)-contact_offset) > .0004 or
            abs(held.cube_clearance(cube_tf, grasped[held.SUPPORT_ID])) > .00015):
        raise RuntimeError(
            'The cube moved or rotated during closure '
            f'(shift {1000*cube_shift:.2f} mm, '
            f'rotation {math.degrees(cube_rotation):.2f} deg); stopping before lift')
    model, kin = held.load_models(node.call, grasp_state)
    gaps = finger_gaps(kin, grasp_state, cube_tf)
    if max(gaps) > .0002 or min(gaps) < -.001:
        raise RuntimeError('The measured grasp did not put both fingers at the cube faces')
    node.get_logger().info(
        'The measured cube stayed within the closure limits; MoveIt collision '
        'geometry shows both finger boxes at contact')

    kin.high[1] = min(kin.high[1], math.radians(42.))
    trajectory, count, _ = plan_initial_lift(grasp_scene, model, kin, tool, grasped, kin.high)
    node.get_logger().info(f'Checked {count} samples for the lift from the measured grasp')
    read_stable_layout(grasped)
    grip = {name: joint_values(grasp_state)[name] for name in GRIPPER}
    execute_stage(node, scene, 'measured 5 mm lift', trajectory, fixed_joints=grip)

    raised = read_stable_layout(grasped, check_cube=False)
    first_rise = raised[held.CUBE_ID].position.z - cube.position.z
    if abs(first_rise-INITIAL_LIFT) > .0015:
        raise RuntimeError(f'Gazebo measured only {1000*first_rise:.2f} mm of initial cube travel')
    node.get_logger().info(f'Gazebo confirmed {1000*first_rise:.2f} mm of initial cube travel')

    lift_scene = read_scene(node, scene)
    lift_tool = held.read_tool_pose(node.call, lift_scene.robot_state)
    model, kin = held.load_models(node.call, lift_scene.robot_state)
    trajectory, _ = held.plan_vertical_move(lift_scene, model, kin, lift_tool, raised, held.EXTRA_LIFT)
    read_stable_layout(raised)
    grip = {name: joint_values(lift_scene.robot_state)[name] for name in GRIPPER}
    state = execute_stage(node, scene, 'measured 20 mm lift', trajectory, fixed_joints=grip)

    final = read_stable_layout(raised, check_cube=False)
    final_cube = final[held.CUBE_ID]
    tool_end = held.read_tool_pose(node.call, state)
    rise = final_cube.position.z-seated[held.CUBE_ID].position.z
    extra_rise = final_cube.position.z-raised[held.CUBE_ID].position.z
    clearance = held.cube_clearance(held.pose_transform(final_cube), final[held.SUPPORT_ID])
    if (abs(extra_rise-held.EXTRA_LIFT) > .0015 or
            abs(rise-INITIAL_LIFT-held.EXTRA_LIFT) > .0015 or
            np.linalg.norm(position(final_cube)-position(tool_end)) > .0015 or clearance <= 0.):
        raise RuntimeError('Gazebo did not confirm the cube followed the full lift')
    node.get_logger().info(f'Pick complete. Cube rose {1000*rise:.2f} mm and has '
                           f'{1000*clearance:.2f} mm of support clearance.')


def main():
    argparse.ArgumentParser(description=__doc__).parse_args()
    rclpy.init(args=['--ros-args', '--disable-external-lib-logs', '--disable-rosout-logs'])
    node = ResetPickStart('run_measured_pick')
    try:
        run_pick(node)
        return 0
    except (RuntimeError, TimeoutError, ValueError, OSError, KeyError) as error:
        node.get_logger().error(str(error))
        return 1
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    raise SystemExit(main())
