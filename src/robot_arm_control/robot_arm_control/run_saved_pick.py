#!/usr/bin/env python3
"""Replay the validated simulated pick from its defined initial state.

This sequence expects the arm at the pose stored with the pre-grasp plan, an
open gripper, and the cube centered on its 25 mm stand. It does not reset the
world or move the cube back to those start conditions.
"""

import math
from pathlib import Path
import time

import rclpy
from action_msgs.msg import GoalStatus
from control_msgs.action import FollowJointTrajectory
from moveit_msgs.action import ExecuteTrajectory
from moveit_msgs.msg import MotionPlanResponse
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.serialization import deserialize_message
from trajectory_msgs.msg import JointTrajectoryPoint
from builtin_interfaces.msg import Duration
from moveit_msgs.srv import GetPlanningScene


ARM = [f'joint_{index}' for index in range(1, 6)]
GRIPPER = [
    'gripper_joint_1', 'gripper_joint_2', 'gripper_joint_3',
    'gripper_joint_4', 'gripper_guide_left_joint',
    'gripper_guide_right_joint',
]
DATA = Path(__file__).resolve().parent / 'data'
PICK_CENTER = (0.0704613924, 0.1410042092, 0.0499991640)
CUBE_START_TOLERANCE = 0.0003
PREGRASP_SPEED_MULTIPLIER = 2


def speed_up_pregrasp(trajectory):
    """Scale the saved pre-grasp timing and its derivatives together."""
    for point in trajectory.points:
        duration = point.time_from_start
        time_ns = duration.sec * 1_000_000_000 + duration.nanosec
        duration.sec, duration.nanosec = divmod(
            time_ns // PREGRASP_SPEED_MULTIPLIER, 1_000_000_000)
        point.velocities = [v * PREGRASP_SPEED_MULTIPLIER for v in point.velocities]
        point.accelerations = [
            a * PREGRASP_SPEED_MULTIPLIER**2 for a in point.accelerations
        ]


def wait_for_arm_to_settle(read_scene, target, destination):
    """Allow controller position feedback to settle within 0.002 rad."""
    deadline = time.monotonic() + 3.0
    consecutive = 0
    while time.monotonic() < deadline:
        joint_state = read_scene().robot_state.joint_state
        joints = dict(zip(joint_state.name, joint_state.position))
        error = max(abs(joints[name] - value)
                    for name, value in zip(ARM, target, strict=True))
        consecutive = consecutive + 1 if error <= 0.002 else 0
        if consecutive == 2:
            return joints
        time.sleep(0.1)
    raise RuntimeError(f'Arm did not settle at {destination}')


class SavedPick(Node):
    """Execute previously validated arm paths and a slow gripper close."""

    def __init__(self):
        super().__init__('run_saved_pick')

    def scene(self):
        client = self.create_client(GetPlanningScene, '/get_planning_scene')
        if not client.wait_for_service(timeout_sec=5):
            raise RuntimeError('MoveIt planning scene service is unavailable')
        request = GetPlanningScene.Request()
        request.components.components = 1023
        future = client.call_async(request)
        rclpy.spin_until_future_complete(self, future, timeout_sec=8)
        if not future.done() or future.result() is None:
            raise RuntimeError('Could not read the MoveIt planning scene')
        return future.result().scene

    @staticmethod
    def wait(node, future, seconds=45):
        rclpy.spin_until_future_complete(node, future, timeout_sec=seconds)
        if not future.done():
            raise TimeoutError('Timed out waiting for the trajectory action')
        return future.result()

    def execute_arm(self, response):
        action = ActionClient(self, ExecuteTrajectory, '/execute_trajectory')
        if not action.wait_for_server(timeout_sec=5):
            raise RuntimeError('MoveIt trajectory action is unavailable')
        goal = ExecuteTrajectory.Goal()
        goal.trajectory = response.trajectory
        goal.controller_names = ['arm_controller']
        handle = self.wait(self, action.send_goal_async(goal))
        if not handle.accepted:
            raise RuntimeError('MoveIt rejected an arm trajectory')
        result = self.wait(self, handle.get_result_async())
        if (result.status != GoalStatus.STATUS_SUCCEEDED or
                result.result.error_code.val != 1):
            raise RuntimeError('Arm trajectory did not complete successfully')

    def close_gripper(self):
        import sys
        sys.path.insert(0, str(DATA.parents[2] / 'six_dof_robot_description' /
                               'scripts'))
        import gripper_fourbar

        target = gripper_fourbar.joint_positions(0.266)
        action = ActionClient(
            self, FollowJointTrajectory,
            '/gripper_controller/follow_joint_trajectory')
        if not action.wait_for_server(timeout_sec=5):
            raise RuntimeError('Gripper trajectory action is unavailable')
        goal = FollowJointTrajectory.Goal()
        goal.trajectory.joint_names = GRIPPER
        start = self.scene().robot_state.joint_state
        positions = dict(zip(start.name, start.position))
        for seconds in (0., 1., 2., 3., 4.):
            u = seconds / 4.
            blend = 10*u**3 - 15*u**4 + 6*u**5
            velocity = (30*u**2 - 60*u**3 + 30*u**4) / 4.
            acceleration = (60*u - 180*u**2 + 120*u**3) / 16.
            point = JointTrajectoryPoint()
            point.positions = [positions[name] + blend *
                               (target[name] - positions[name])
                               for name in GRIPPER]
            point.velocities = [velocity * (target[name] - positions[name])
                                for name in GRIPPER]
            point.accelerations = [acceleration *
                                   (target[name] - positions[name])
                                   for name in GRIPPER]
            point.time_from_start = Duration(
                sec=int(seconds),
                nanosec=int((seconds - int(seconds)) * 1e9))
            goal.trajectory.points.append(point)
        handle = self.wait(self, action.send_goal_async(goal))
        if not handle.accepted:
            raise RuntimeError('Gripper controller rejected the close command')
        result = self.wait(self, handle.get_result_async())
        if (result.status != GoalStatus.STATUS_SUCCEEDED or
                result.result.error_code != 0):
            raise RuntimeError('Gripper did not reach contact opening')

    def lift_five_mm(self):
        """Create a slow vertical lift from the measured closed-grasp state."""
        import numpy as np
        import xml.etree.ElementTree as ET
        from moveit_msgs.srv import GetPositionFK
        from rcl_interfaces.srv import GetParameters
        from moveit.core.robot_model import RobotModel
        from moveit.core.planning_scene import PlanningScene
        from moveit.core.collision_detection import CollisionRequest, CollisionResult
        import sys
        sys.path.insert(0, str(DATA.parents[2] / 'robot_arm_control' /
                               'robot_arm_control'))
        import validate_local_grasps as validation

        scene = self.scene()
        start_state = scene.robot_state
        joint_state = start_state.joint_state
        current = dict(zip(joint_state.name, joint_state.position))
        q = np.array([current[name] for name in ARM])
        client = self.create_client(GetParameters, '/move_group/get_parameters')
        if not client.wait_for_service(timeout_sec=5):
            raise RuntimeError('MoveIt parameter service is unavailable')
        request = GetParameters.Request()
        request.names = ['robot_description']
        future = client.call_async(request)
        rclpy.spin_until_future_complete(self, future, timeout_sec=8)
        if not future.done() or future.result() is None:
            raise RuntimeError('Could not read the active robot model')
        model_xml = ET.fromstring(future.result().values[0].string_value)
        kinematics = validation.Kinematics(model_xml, start_state)
        fk = GetPositionFK.Request()
        fk.header.frame_id = 'world'
        fk.robot_state = start_state
        fk.fk_link_names = ['grasp_contact']
        future = self.create_client(GetPositionFK, '/compute_fk').call_async(fk)
        rclpy.spin_until_future_complete(self, future, timeout_sec=8)
        if not future.done() or future.result().error_code.val != 1:
            raise RuntimeError('Could not read the grasp frame pose')
        pose = future.result().pose_stamped[0].pose
        origin = np.array([pose.position.x, pose.position.y, pose.position.z])
        direction = kinematics.fk(q)[1]
        knots = [q]
        for height in np.arange(0.0005, 0.00501, 0.0005):
            target = origin + np.array([0.0, 0.0, height])
            candidate = kinematics.solve(target, direction, knots[-1], 100)
            achieved, approach, _, _ = kinematics.fk(candidate)
            if (np.linalg.norm(achieved - target) > 0.00015 or
                    approach @ direction < math.cos(math.radians(2)) or
                    np.max(np.abs(candidate - knots[-1])) > 0.05):
                raise RuntimeError('Stopped: 5 mm lift IK check failed')
            knots.append(candidate)

        local_model = RobotModel(
            str(DATA.parents[2] / 'six_dof_robot_description' / 'urdf' /
                'robot_fourbar_moveit.urdf'),
            str(DATA.parents[2] / 'six_dof_robot_moveit_config' / 'config' /
                'Robotic Arm Assembly.srdf'))
        local = PlanningScene(local_model)
        cube = next(obj for obj in scene.world.collision_objects
                    if obj.id == 'pick_cube_01')
        for obj in scene.world.collision_objects:
            if obj.id != 'pick_cube_01':
                local.apply_collision_object(obj)
        # The cube begins seated on the support. Permit that initial contact
        # in this local lift check while retaining all other collision checks.
        local.allowed_collision_matrix.set_entry(
            'pick_cube_01', 'pick_cube_support_01', True)
        attached = __import__('moveit_msgs.msg', fromlist=[
            'AttachedCollisionObject']).AttachedCollisionObject()
        attached.link_name = 'grasp_contact'
        attached.touch_links = ['finger_1', 'finger_2']
        attached.object = cube
        attached.object.header.frame_id = 'grasp_contact'
        attached.object.pose.position.x = 0.0
        attached.object.pose.position.y = 0.0
        attached.object.pose.position.z = 0.0
        attached.object.pose.orientation.w = 1.0
        local.process_attached_collision_object(attached)

        def collides(arm):
            state = type(start_state)()
            state = __import__('copy').deepcopy(start_state)
            for name, value in zip(ARM, arm):
                state.joint_state.position[
                    state.joint_state.name.index(name)] = float(value)
            local.set_current_state(state)
            result = CollisionResult()
            local.check_collision(CollisionRequest(), result)
            return result.collision

        if any(collides(arm) for arm in knots):
            raise RuntimeError('Stopped: attached-cube lift collides locally')
        action = ActionClient(
            self, FollowJointTrajectory,
            '/arm_controller/follow_joint_trajectory')
        if not action.wait_for_server(timeout_sec=5):
            raise RuntimeError('Arm trajectory action is unavailable')
        goal = FollowJointTrajectory.Goal()
        goal.trajectory.joint_names = ARM
        points = np.array(knots)
        duration = 8.0
        for seconds in np.linspace(0.0, duration, 161):
            u = seconds / duration
            blend = 10*u**3 - 15*u**4 + 6*u**5
            index = min(len(points)-2, int(blend*(len(points)-1)))
            fraction = blend*(len(points)-1)-index
            arm = points[index]*(1-fraction)+points[index+1]*fraction
            point = JointTrajectoryPoint()
            point.positions = arm.tolist()
            point.time_from_start = Duration(
                sec=int(seconds),
                nanosec=int((seconds-int(seconds))*1e9))
            goal.trajectory.points.append(point)
        handle = self.wait(self, action.send_goal_async(goal))
        if not handle.accepted:
            raise RuntimeError('Arm controller rejected the 5 mm lift')
        result = self.wait(self, handle.get_result_async())
        if (result.status != GoalStatus.STATUS_SUCCEEDED or
                result.result.error_code != 0):
            raise RuntimeError('The 5 mm lift did not complete successfully')

    def lift_another_twenty_mm(self):
        """Verify the cube is held, then lift it 20 mm more in Gazebo."""
        if __package__:
            from . import held_cube_lift
        else:
            import held_cube_lift

        def read_service(service_type, name, request):
            client = self.create_client(service_type, name)
            try:
                if not client.wait_for_service(timeout_sec=5):
                    raise RuntimeError(f'Service unavailable: {name}')
                response = self.wait(self, client.call_async(request), seconds=8)
                if response is None:
                    raise RuntimeError(f'No response from {name}')
                return response
            finally:
                self.destroy_client(client)

        measured = held_cube_lift.read_gazebo_poses()
        scene = self.scene()
        initial_pose = held_cube_lift.read_tool_pose(read_service, scene.robot_state)
        model, kin = held_cube_lift.load_models(read_service, scene.robot_state)
        trajectory, clearance = held_cube_lift.plan_vertical_move(
            scene, model, kin, initial_pose, measured, held_cube_lift.EXTRA_LIFT)
        action = ActionClient(
            self, FollowJointTrajectory, '/arm_controller/follow_joint_trajectory')
        try:
            if not action.wait_for_server(timeout_sec=5):
                raise RuntimeError('Arm trajectory action is unavailable')
            current = self.scene()
            start = dict(zip(scene.robot_state.joint_state.name,
                             scene.robot_state.joint_state.position))
            now = dict(zip(current.robot_state.joint_state.name,
                           current.robot_state.joint_state.position))
            if (current.world != scene.world or
                    current.allowed_collision_matrix != scene.allowed_collision_matrix or
                    current.robot_state.attached_collision_objects or
                    max(abs(now[name] - start[name]) for name in ARM + GRIPPER) > 0.001):
                raise RuntimeError('Robot or scene changed during extra lift planning')
            self.get_logger().info(
                f'Lifting 20 mm more with {1000 * clearance:.2f} mm '
                'minimum predicted support clearance')
            goal = FollowJointTrajectory.Goal(trajectory=trajectory)
            handle = self.wait(self, action.send_goal_async(goal), seconds=8)
            if not handle.accepted:
                raise RuntimeError('Arm controller rejected the extra lift')
            result = self.wait(self, handle.get_result_async())
            if (result.status != GoalStatus.STATUS_SUCCEEDED or
                    result.result.error_code != 0):
                raise RuntimeError('The extra lift did not complete successfully')
        finally:
            action.destroy()

        final = held_cube_lift.read_gazebo_poses()
        end = held_cube_lift.read_tool_pose(read_service, self.scene().robot_state)
        cube = final[held_cube_lift.CUBE_ID]
        previous_cube = measured[held_cube_lift.CUBE_ID]
        cube_rise = cube.position.z - previous_cube.position.z
        if (abs(cube_rise - held_cube_lift.EXTRA_LIFT) > 0.0015 or
                abs(end.position.z - initial_pose.position.z -
                    held_cube_lift.EXTRA_LIFT) > 0.001 or
                math.dist((cube.position.x, cube.position.y, cube.position.z),
                          (end.position.x, end.position.y, end.position.z)) > 0.0015):
            raise RuntimeError('Gazebo did not confirm the cube followed the extra lift')
        clearance = held_cube_lift.cube_clearance(
            held_cube_lift.pose_transform(cube), final[held_cube_lift.SUPPORT_ID])
        self.get_logger().info(
            f'Gazebo confirmed an extra {1000 * cube_rise:.2f} mm of cube travel '
            f'and {1000 * clearance:.2f} mm of final clearance')

    def finish_pick(self, descent):
        """Wait for the arm to settle at pre-grasp, then pick and lift."""
        target = descent.trajectory.joint_trajectory.points[0].positions
        wait_for_arm_to_settle(self.scene, target, 'the saved descent start')

        self.get_logger().info('Executing validated 40 mm descent')
        self.execute_arm(descent)
        self.get_logger().info('Closing gripper slowly to modeled contact')
        self.close_gripper()
        self.get_logger().info('Lifting cube 5 mm slowly')
        self.lift_five_mm()
        self.lift_another_twenty_mm()

    def run(self):
        scene = self.scene()
        objects = {obj.id: obj for obj in scene.world.collision_objects}
        if not {'ground_plane', 'pick_cube_01',
                'pick_cube_support_01'} <= objects.keys():
            raise RuntimeError('Expected ground, cube and cube support in scene')
        cube = objects['pick_cube_01'].pose.position
        if math.dist((cube.x, cube.y, cube.z), PICK_CENTER) > CUBE_START_TOLERANCE:
            raise RuntimeError('Cube is not at the validated stand position')
        joints = dict(zip(scene.robot_state.joint_state.name,
                          scene.robot_state.joint_state.position))
        if any(abs(joints[name]) > 0.01 for name in GRIPPER):
            raise RuntimeError('Gripper must be open before running the sequence')

        plans = []
        for filename in ('pregrasp_plan.cdr', 'descent_plan.cdr'):
            response = deserialize_message(
                (DATA / filename).read_bytes(), MotionPlanResponse)
            if response.error_code.val != 1:
                raise RuntimeError(f'Saved plan is invalid: {filename}')
            trajectory = response.trajectory.joint_trajectory
            if trajectory.joint_names != ARM or not trajectory.points:
                raise RuntimeError(f'Saved trajectory is malformed: {filename}')
            plans.append(response)

        if max(abs(joints[name] - value) for name, value in zip(
                ARM, plans[0].trajectory.joint_trajectory.points[0].positions
        )) > 0.002:
            raise RuntimeError('Arm is not at the validated initial pose')

        speed_up_pregrasp(plans[0].trajectory.joint_trajectory)
        self.get_logger().info('Executing validated pre-grasp path at double speed')
        self.execute_arm(plans[0])
        self.finish_pick(plans[1])


def main():
    """Run the saved pick and both lifts from the expected start state."""
    rclpy.init()
    node = SavedPick()
    try:
        node.run()
    except (RuntimeError, TimeoutError, OSError, ValueError) as error:
        node.get_logger().error(str(error))
        return 1
    finally:
        node.destroy_node()
        rclpy.shutdown()
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
