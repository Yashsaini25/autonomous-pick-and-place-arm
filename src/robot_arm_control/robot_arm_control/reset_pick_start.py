#!/usr/bin/env python3
"""Release the cube onto its support and return the arm to pick start.

The script lowers a lifted cube to the release height, opens the gripper,
updates MoveIt with the settled cube pose, and returns to the saved arm start.
"""

import math
import sys
import threading
from copy import deepcopy
from pathlib import Path

import rclpy
from action_msgs.msg import GoalStatus
from control_msgs.action import FollowJointTrajectory
from geometry_msgs.msg import Pose
from moveit_msgs.action import MoveGroup, ExecuteTrajectory
from moveit_msgs.msg import CollisionObject, Constraints, JointConstraint, MotionPlanResponse
from moveit_msgs.srv import ApplyPlanningScene, GetPlanningScene
from rclpy.action import ActionClient
from rclpy.serialization import deserialize_message
from rclpy.node import Node
from trajectory_msgs.msg import JointTrajectoryPoint
from builtin_interfaces.msg import Duration


ARM = [f'joint_{index}' for index in range(1, 6)]
GRIPPER = [
    'gripper_joint_1', 'gripper_joint_2', 'gripper_joint_3',
    'gripper_joint_4', 'gripper_guide_left_joint',
    'gripper_guide_right_joint',
]
INITIAL = (0.099929667, 0.059782219, -0.060503376,
           0.000035956, 0.000913284)
SUPPORT_XY = (0.0704613924, 0.1410042092)
SUPPORT_TOP = 0.04
DESCRIPTION_SCRIPTS = (Path(__file__).resolve().parents[2] /
                        'six_dof_robot_description' / 'scripts')


class ResetPickStart(Node):
    """Perform the approved reset using the running simulation stack."""

    def __init__(self):
        super().__init__('reset_pick_start')

    def call(self, service_type, name, request, timeout=8.0):
        client = self.create_client(service_type, name)
        try:
            if not client.wait_for_service(timeout_sec=5.0):
                raise RuntimeError(f'Service unavailable: {name}')
            future = client.call_async(request)
            rclpy.spin_until_future_complete(self, future, timeout_sec=timeout)
            if not future.done() or future.result() is None:
                raise TimeoutError(f'Service timed out: {name}')
            return future.result()
        finally:
            self.destroy_client(client)

    def action(self, action_type, name, goal, timeout=60.0):
        client = ActionClient(self, action_type, name)
        try:
            if not client.wait_for_server(timeout_sec=5.0):
                raise RuntimeError(f'Action unavailable: {name}')
            future = client.send_goal_async(goal)
            rclpy.spin_until_future_complete(self, future, timeout_sec=8.0)
            if not future.done() or not future.result().accepted:
                raise RuntimeError(f'Action goal rejected: {name}')
            result = future.result().get_result_async()
            rclpy.spin_until_future_complete(self, result, timeout_sec=timeout)
            if not result.done():
                raise TimeoutError(f'Action timed out: {name}')
            return result.result()
        finally:
            client.destroy()

    def scene(self):
        request = GetPlanningScene.Request()
        request.components.components = 1023
        return self.call(GetPlanningScene, '/get_planning_scene', request).scene

    def lower_cube_for_release(self, scene):
        """Lower the held cube to the validated release height before opening."""
        if __package__:
            from . import held_cube_lift
        else:
            import held_cube_lift

        measured = held_cube_lift.read_gazebo_poses()
        cube = measured[held_cube_lift.CUBE_ID]
        support = measured[held_cube_lift.SUPPORT_ID]
        seated_height = support.position.z + (
            held_cube_lift.SUPPORT_SIZE[2] + held_cube_lift.CUBE_SIZE[2]) / 2
        above_seat = cube.position.z - seated_height
        if (math.dist((support.position.x, support.position.y), SUPPORT_XY) > 0.0001 or
                abs(seated_height - SUPPORT_TOP - 0.01) > 0.0001 or
                math.dist((cube.position.x, cube.position.y), SUPPORT_XY) > 0.0003 or
                not -0.0003 <= above_seat <= 0.027):
            raise RuntimeError('Gazebo cube or support is outside the saved reset layout')
        height = held_cube_lift.RELEASE_HEIGHT
        if above_seat <= height + 0.0005:
            return

        state = scene.robot_state
        joints = dict(zip(state.joint_state.name, state.joint_state.position))
        sys.path.insert(0, str(DESCRIPTION_SCRIPTS))
        import gripper_fourbar
        nearest_grasp = gripper_fourbar.joint_positions(0.266)
        if max(abs(joints[name] - nearest_grasp[name]) for name in GRIPPER) > 0.025:
            raise RuntimeError('Gripper is outside the expected hold position')

        pose = held_cube_lift.read_tool_pose(self.call, state)
        model, kin = held_cube_lift.load_models(self.call, state)
        trajectory, clearance = held_cube_lift.plan_vertical_move(
            scene, model, kin, pose, measured, height - above_seat)
        current = self.scene()
        current_joints = dict(zip(current.robot_state.joint_state.name,
                                  current.robot_state.joint_state.position))
        if (current.world != scene.world or
                current.allowed_collision_matrix != scene.allowed_collision_matrix or
                current.robot_state.attached_collision_objects or
                max(abs(current_joints[name] - joints[name])
                    for name in ARM + GRIPPER) > 0.001):
            raise RuntimeError('Robot or scene changed during reset planning')

        self.get_logger().info(
            f'Lowering the cube to the 5 mm release height '
            f'with {clearance*1000:.2f} mm minimum predicted support clearance')
        result = self.action(
            FollowJointTrajectory, '/arm_controller/follow_joint_trajectory',
            FollowJointTrajectory.Goal(trajectory=trajectory))
        if result.status != GoalStatus.STATUS_SUCCEEDED or result.result.error_code != 0:
            raise RuntimeError('Could not lower the cube to the release height')
        lowered = held_cube_lift.read_gazebo_poses()[held_cube_lift.CUBE_ID]
        endpoint = held_cube_lift.read_tool_pose(self.call, self.scene().robot_state)
        if (abs(lowered.position.z - seated_height - height) > 0.0005 or
                math.dist((lowered.position.x, lowered.position.y), SUPPORT_XY) > 0.0003 or
                math.dist((lowered.position.x, lowered.position.y, lowered.position.z),
                          (endpoint.position.x, endpoint.position.y, endpoint.position.z))
                > 0.0007):
            raise RuntimeError('Gazebo did not confirm the cube followed the lowering move')

    def open_gripper(self):
        sys.path.insert(0, str(DESCRIPTION_SCRIPTS))
        import gripper_fourbar

        target = gripper_fourbar.joint_positions(1.0)
        scene = self.scene()
        current = dict(zip(scene.robot_state.joint_state.name,
                           scene.robot_state.joint_state.position))
        if max(abs(current[name]) for name in GRIPPER) < 0.01:
            return
        goal = FollowJointTrajectory.Goal()
        goal.trajectory.joint_names = GRIPPER
        for seconds in (0.0, 1.0, 2.0, 3.0, 4.0):
            u = seconds / 4.0
            blend = 10*u**3 - 15*u**4 + 6*u**5
            velocity = (30*u**2 - 60*u**3 + 30*u**4) / 4.0
            acceleration = (60*u - 180*u**2 + 120*u**3) / 16.0
            point = JointTrajectoryPoint()
            point.positions = [current[name] + blend *
                               (target[name] - current[name])
                               for name in GRIPPER]
            point.velocities = [velocity * (target[name] - current[name])
                                for name in GRIPPER]
            point.accelerations = [acceleration *
                                   (target[name] - current[name])
                                   for name in GRIPPER]
            point.time_from_start = Duration(
                sec=int(seconds),
                nanosec=int((seconds - int(seconds)) * 1e9))
            goal.trajectory.points.append(point)
        result = self.action(
            FollowJointTrajectory, '/gripper_controller/follow_joint_trajectory',
            goal)
        if (result.status != GoalStatus.STATUS_SUCCEEDED or
                result.result.error_code != 0):
            raise RuntimeError('Gripper did not open successfully')

    @staticmethod
    def wait_for_settled_cube(timeout=10.0):
        from gz.transport import Node as GzNode
        from gz.msgs.pose_v_pb2 import Pose_V

        transport = GzNode()
        samples = []
        event = threading.Event()

        def receive(message):
            for pose in message.pose:
                if pose.name == 'pick_cube_01':
                    samples.append(pose)
                    if len(samples) >= 6:
                        recent = samples[-6:]
                        point = pose.position
                        if max(math.dist(
                                (p.position.x, p.position.y, p.position.z),
                                (point.x, point.y, point.z)) for p in recent) < 0.00002:
                            event.set()

        transport.subscribe(Pose_V, '/world/empty/pose/info', receive)
        try:
            if not event.wait(timeout):
                raise TimeoutError('Cube did not settle in Gazebo')
        finally:
            transport.unsubscribe('/world/empty/pose/info')
        measured = samples[-1]
        x, y, z = measured.position.x, measured.position.y, measured.position.z
        if (math.dist((x, y), SUPPORT_XY) > 0.0003 or
                abs(z - (SUPPORT_TOP + 0.01)) > 0.0003):
            raise RuntimeError('Cube did not settle on the expected support')
        pose = Pose()
        pose.position.x, pose.position.y, pose.position.z = x, y, z
        pose.orientation.x = measured.orientation.x
        pose.orientation.y = measured.orientation.y
        pose.orientation.z = measured.orientation.z
        pose.orientation.w = measured.orientation.w
        return pose

    def synchronize_cube(self, pose):
        scene = self.scene()
        objects = {obj.id: obj for obj in scene.world.collision_objects}
        if not {'pick_cube_01', 'pick_cube_support_01',
                'ground_plane'} <= objects.keys():
            raise RuntimeError('Required cube, support or ground is missing')
        cube = deepcopy(objects['pick_cube_01'])
        cube.pose = pose
        cube.operation = CollisionObject.ADD
        request = ApplyPlanningScene.Request()
        request.scene.is_diff = True
        request.scene.robot_state.is_diff = True
        request.scene.world.collision_objects = [cube]
        response = self.call(ApplyPlanningScene, '/apply_planning_scene', request)
        if not response.success:
            raise RuntimeError('MoveIt did not accept the settled cube pose')

    def retreat_after_release(self):
        """Move open fingers up to pre-grasp before planning the return."""
        import numpy as np
        from moveit.core.collision_detection import CollisionRequest, CollisionResult
        from moveit.core.planning_scene import PlanningScene

        if __package__:
            from . import held_cube_lift
        else:
            import held_cube_lift

        scene = self.scene()
        state = scene.robot_state
        tool = held_cube_lift.read_tool_pose(self.call, state).position
        if (math.dist((tool.x, tool.y), SUPPORT_XY) > 0.002 or
                not SUPPORT_TOP + 0.008 <= tool.z <= SUPPORT_TOP + 0.018):
            return

        joints = dict(zip(state.joint_state.name, state.joint_state.position))
        saved = Path(__file__).resolve().parent / 'data/descent_plan.cdr'
        plan = deserialize_message(saved.read_bytes(), MotionPlanResponse)
        descent = plan.trajectory.joint_trajectory
        if plan.error_code.val != 1 or descent.joint_names != ARM or not descent.points:
            raise RuntimeError('The saved descent is unavailable for the reset retreat')
        start = np.array([joints[name] for name in ARM])
        target = np.array(descent.points[0].positions)
        acm = scene.allowed_collision_matrix
        if (max(abs(joints[name]) for name in GRIPPER) > 0.01 or
                max(abs(target - start)) > 0.4 or state.attached_collision_objects or
                scene.world.octomap.octomap.data or acm.default_entry_names or
                any(p.padding != 0 for p in scene.link_padding) or
                any(s.scale != 1 for s in scene.link_scale)):
            raise RuntimeError('The release state differs from the validated retreat setup')
        model, kin = held_cube_lift.load_models(self.call, state)
        local = PlanningScene(model)
        for obj in scene.world.collision_objects:
            local.apply_collision_object(obj)
        for row, name in enumerate(acm.entry_names):
            for other, allowed in zip(acm.entry_names, acm.entry_values[row].enabled):
                local.allowed_collision_matrix.set_entry(name, other, bool(allowed))

        goal = ExecuteTrajectory.Goal(controller_names=['arm_controller'])
        trajectory = goal.trajectory.joint_trajectory
        trajectory.joint_names = ARM
        sample = deepcopy(state)
        indices = [sample.joint_state.name.index(name) for name in ARM]
        request = CollisionRequest()
        height = kin.fk(start)[0][2]
        for tick in range(281):
            u = tick / 280
            blend = u**3 * (10 + u * (-15 + 6*u))
            arm = start + blend * (target - start)
            for index, value in zip(indices, arm):
                sample.joint_state.position[index] = float(value)
            local.set_current_state(sample)
            result = CollisionResult()
            local.check_collision(request, result)
            current_height = kin.fk(arm)[0][2]
            if (result.collision or current_height < height - 0.000001 or
                    np.any(arm < kin.low) or np.any(arm > kin.high)):
                raise RuntimeError('Could not verify a clear retreat from the release pose')
            height = max(height, current_height)
            duration_ns = tick * 50_000_000
            trajectory.points.append(JointTrajectoryPoint(
                positions=arm.tolist(),
                time_from_start=Duration(sec=duration_ns // 1_000_000_000,
                                         nanosec=duration_ns % 1_000_000_000)))

        current = self.scene()
        measured = dict(zip(current.robot_state.joint_state.name,
                            current.robot_state.joint_state.position))
        if (current.world != scene.world or
                current.allowed_collision_matrix != scene.allowed_collision_matrix or
                max(abs(measured[name] - joints[name]) for name in ARM + GRIPPER) > 0.001):
            raise RuntimeError('Robot or scene changed while checking the reset retreat')
        self.get_logger().info('Retreating to pre-grasp before returning to start')
        result = self.action(ExecuteTrajectory, '/execute_trajectory', goal)
        if (result.status != GoalStatus.STATUS_SUCCEEDED or
                result.result.error_code.val != 1):
            raise RuntimeError('The retreat to pre-grasp did not complete')

    def plan_and_return_arm(self):
        scene = self.scene()
        state = scene.robot_state
        current = dict(zip(state.joint_state.name, state.joint_state.position))
        goal = MoveGroup.Goal()
        request = goal.request
        request.group_name = 'arm'
        request.pipeline_id = 'ompl'
        request.start_state = deepcopy(state)
        request.start_state.is_diff = False
        request.num_planning_attempts = 3
        request.allowed_planning_time = 8.0
        request.max_velocity_scaling_factor = 0.1
        request.max_acceleration_scaling_factor = 0.1
        constraints = Constraints()
        constraints.name = 'return_to_pick_start'
        for name, position in zip(ARM, INITIAL):
            constraints.joint_constraints.append(JointConstraint(
                joint_name=name, position=position,
                tolerance_above=0.001, tolerance_below=0.001, weight=1.0))
        request.goal_constraints = [constraints]
        goal.planning_options.plan_only = True
        response = self.action(MoveGroup, '/move_action', goal)
        result = response.result
        trajectory = result.planned_trajectory
        if result.error_code.val != 1 or not trajectory.joint_trajectory.points:
            raise RuntimeError('MoveIt could not plan the return to initial pose')
        names = trajectory.joint_trajectory.joint_names
        if names != ARM:
            raise RuntimeError('Return plan contains unexpected joints')
        end = trajectory.joint_trajectory.points[-1].positions
        if max(abs(a - b) for a, b in zip(end, INITIAL)) > 0.001:
            raise RuntimeError('Return plan endpoint differs from saved start')
        self.get_logger().info('Return plan ready, executing arm only')
        execution = ExecuteTrajectory.Goal()
        execution.trajectory = trajectory
        execution.controller_names = ['arm_controller']
        executed = self.action(ExecuteTrajectory, '/execute_trajectory', execution)
        if (executed.status != GoalStatus.STATUS_SUCCEEDED or
                executed.result.error_code.val != 1):
            raise RuntimeError('Arm return trajectory failed')
        final = self.scene().robot_state.joint_state
        values = dict(zip(final.name, final.position))
        if max(abs(values[name] - target)
               for name, target in zip(ARM, INITIAL)) > 0.002:
            raise RuntimeError('Arm stopped outside the initial joint tolerance')
        if max(abs(values[name]) for name in GRIPPER) > 0.01:
            raise RuntimeError('Gripper is not open at the reset endpoint')
        if max(abs(current[name] - values[name]) for name in ARM) < 0.001:
            self.get_logger().info('Arm was already at the saved start pose')

    def run(self):
        scene = self.scene()
        objects = {obj.id for obj in scene.world.collision_objects}
        if not {'pick_cube_01', 'pick_cube_support_01',
                'ground_plane'} <= objects:
            raise RuntimeError('Required pick scene objects are missing')
        self.lower_cube_for_release(scene)
        self.open_gripper()
        pose = self.wait_for_settled_cube()
        self.synchronize_cube(pose)
        self.retreat_after_release()
        self.plan_and_return_arm()
        self.get_logger().info(
            'Reset complete. Arm initial, gripper open, cube on support.')


def main():
    """Run one guarded reset using the existing simulation processes."""
    rclpy.init()
    node = ResetPickStart()
    try:
        node.run()
        return 0
    except (RuntimeError, TimeoutError, OSError, ValueError) as error:
        node.get_logger().error(str(error))
        return 1
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    raise SystemExit(main())
