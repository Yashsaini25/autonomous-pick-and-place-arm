#!/usr/bin/env python3

"""ROS 2 coordinator for the autonomous robotic arm."""

import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient

from moveit_msgs.action import MoveGroup
from moveit_msgs.msg import MoveItErrorCodes
from moveit_msgs.msg import Constraints, JointConstraint
from pathlib import Path
from control_msgs.action import FollowJointTrajectory
from control_msgs.msg import JointTrajectoryControllerState
import time
from action_msgs.msg import GoalStatus
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint
from builtin_interfaces.msg import Duration

import math
import sys

from ament_index_python.packages import get_package_share_directory

description_share = Path(
    get_package_share_directory('six_dof_robot_description')
)

kinematics_script = description_share / 'scripts'

if not kinematics_script.is_file() and not kinematics_script.is_dir():
    kinematics_script = Path.home() / (
        'autonomous_pick_place_ws/src/'
        'six_dof_robot_description/scripts'
    )

sys.path.insert(0, str(kinematics_script))

from gripper_fourbar import joint_positions



class PickPlaceCoordinator(Node):
    """Coordinate MoveIt arm motion and four-bar gripper control."""

    def __init__(self):
        super().__init__('pick_place_coordinator')

        self.arm_joint_names = [
            'joint_1',
            'joint_2',
            'joint_3',
            'joint_4',
            'joint_5',
        ]

        self.gripper_joint_names = [
            'gripper_joint_1',
            'gripper_joint_2',
            'gripper_joint_3',
            'gripper_joint_4',
            'gripper_guide_left_joint',
            'gripper_guide_right_joint',
        ]

        self.move_group_client = ActionClient(
            self,
            MoveGroup,
            '/move_action',
        )

        self.gripper_client = ActionClient(
            self,
            FollowJointTrajectory,
            '/gripper_controller/follow_joint_trajectory',
        )

        self.get_logger().info(
            'Pick-and-place coordinator initialized'
        )


    def generate_gripper_trajectory(
        self,
        start_openness,
        target_openness,
        duration=3.0,
        steps=10,
    ):
        """Generate a four-bar-consistent gripper trajectory."""

        if not (
            math.isfinite(start_openness)
            and math.isfinite(target_openness)
            and math.isfinite(duration)
        ):
            raise ValueError('Trajectory parameters must be finite')

        if not (
            0.0 <= start_openness <= 1.0
            and 0.0 <= target_openness <= 1.0
        ):
            raise ValueError('Openness must be between 0 and 1')

        if duration <= 0 or steps < 1:
            raise ValueError('Invalid trajectory duration or steps')

        trajectory = JointTrajectory()
        trajectory.joint_names = self.gripper_joint_names

        for i in range(steps + 1):
            t = i / steps
            smooth = 3*t*t - 2*t*t*t

            openness = (
                start_openness
                + (target_openness - start_openness) * smooth
            )

            positions = joint_positions(openness)

            point = JointTrajectoryPoint()
            point.positions = [
                positions[name]
                for name in self.gripper_joint_names
            ]

            total_ns = round(duration * t * 1e9)

            point.time_from_start = Duration(
                sec=total_ns // 1000000000,
                nanosec=total_ns % 1000000000,
            )

            trajectory.points.append(point)

        return trajectory



    def execute_gripper_trajectory(
        self,
        trajectory,
        timeout_sec=15.0,
    ):
        """Execute a gripper trajectory and verify the action result."""

        if not trajectory.points:
            raise ValueError('Cannot execute an empty trajectory')

        if trajectory.joint_names != self.gripper_joint_names:
            raise ValueError('Unexpected gripper joint names or order')

        if not self.gripper_client.wait_for_server(
            timeout_sec=5.0
        ):
            raise RuntimeError('Gripper action server unavailable')

        goal = FollowJointTrajectory.Goal()
        goal.trajectory = trajectory

        self.get_logger().info('Sending gripper trajectory...')

        send_future = self.gripper_client.send_goal_async(goal)

        rclpy.spin_until_future_complete(
            self,
            send_future,
            timeout_sec=timeout_sec,
        )

        if not send_future.done():
            raise TimeoutError('Gripper goal acceptance timed out')

        goal_handle = send_future.result()

        if goal_handle is None or not goal_handle.accepted:
            raise RuntimeError('Gripper trajectory goal rejected')

        self.get_logger().info('Gripper goal accepted')

        result_future = goal_handle.get_result_async()

        rclpy.spin_until_future_complete(
            self,
            result_future,
            timeout_sec=timeout_sec,
        )

        if not result_future.done():
            self.get_logger().error(
                'Gripper execution timed out. Requesting cancellation.'
            )

            cancel_future = goal_handle.cancel_goal_async()

            rclpy.spin_until_future_complete(
                self,
                cancel_future,
                timeout_sec=5.0,
            )

            if not cancel_future.done():
                raise TimeoutError(
                    'Cancellation response timed out. '
                    'Gripper motion state is uncertain.'
                )

            cancel_response = cancel_future.result()

            if cancel_response is None:
                raise RuntimeError(
                    'Cancellation returned no response. '
                    'Gripper motion state is uncertain.'
                )

            if not cancel_response.goals_canceling:
                raise RuntimeError(
                    'Controller did not confirm cancellation request. '
                    'Gripper motion state is uncertain.'
                )

            rclpy.spin_until_future_complete(
                self,
                result_future,
                timeout_sec=5.0,
            )

            if not result_future.done():
                raise TimeoutError(
                    'Cancellation was accepted, but no final action '
                    'result was received. Motion state is uncertain.'
                )

            raise TimeoutError(
                'Gripper execution timed out; cancellation requested '
                'and final action result received.'
            )

        action_result = result_future.result()

        if action_result is None:
            raise RuntimeError('Gripper returned no action result')

        status = action_result.status
        result = action_result.result

        if status != GoalStatus.STATUS_SUCCEEDED:
            raise RuntimeError(
                f'Gripper action failed with status {status}'
            )

        if result.error_code != FollowJointTrajectory.Result.SUCCESSFUL:
            raise RuntimeError(
                'Gripper controller error: '
                f'{result.error_code} {result.error_string}'
            )

        self.get_logger().info(
            'Gripper trajectory executed successfully'
        )

        return True



    def generate_arm_goal(
        self,
        joint_positions,
        execute=False,
    ):
        """Generate a validated MoveIt joint-space arm goal."""

        joint_limits = [
            (-1.5708, 1.5708),
            (-0.3491, 0.7854),
            (-1.3090, 1.3090),
            (-0.7854, 0.7854),
            (-1.5708, 1.5708),
        ]

        if len(joint_positions) != len(self.arm_joint_names):
            raise ValueError(
                'Arm target must contain exactly five positions'
            )

        for name, position, limits in zip(
            self.arm_joint_names,
            joint_positions,
            joint_limits,
        ):
            if not math.isfinite(position):
                raise ValueError(
                    f'Non-finite target for {name}'
                )

            lower, upper = limits

            if not lower <= position <= upper:
                raise ValueError(
                    f'{name} target {position} outside '
                    f'limits [{lower}, {upper}]'
                )

        goal = MoveGroup.Goal()

        request = goal.request
        request.group_name = 'arm'
        request.pipeline_id = 'ompl'
        request.num_planning_attempts = 5
        request.allowed_planning_time = 5.0
        request.max_velocity_scaling_factor = 0.2
        request.max_acceleration_scaling_factor = 0.2

        # Use the robot's current state as the planning start.
        request.start_state.is_diff = True

        constraints = Constraints()
        constraints.name = 'arm_joint_target'

        for name, position in zip(
            self.arm_joint_names,
            joint_positions,
        ):
            constraint = JointConstraint()
            constraint.joint_name = name
            constraint.position = float(position)
            constraint.tolerance_above = 0.001
            constraint.tolerance_below = 0.001
            constraint.weight = 1.0

            constraints.joint_constraints.append(constraint)

        request.goal_constraints.append(constraints)

        goal.planning_options.plan_only = not execute
        goal.planning_options.replan = False

        return goal



    def execute_arm_goal(self, goal, timeout_sec=30.0):
        """Submit a MoveIt goal and validate its action result."""

        if not isinstance(goal, MoveGroup.Goal):
            raise TypeError('Expected a MoveGroup.Goal')

        if not math.isfinite(timeout_sec) or timeout_sec <= 0:
            raise ValueError('Timeout must be positive and finite')

        if goal.request.group_name != 'arm':
            raise ValueError('Only the arm planning group is supported')

        if not self.move_group_client.wait_for_server(
            timeout_sec=5.0
        ):
            raise RuntimeError('MoveIt action server unavailable')

        mode = (
            'planning only'
            if goal.planning_options.plan_only
            else 'planning and execution'
        )

        self.get_logger().info(
            f'Sending MoveIt arm goal ({mode})...'
        )

        send_future = self.move_group_client.send_goal_async(goal)

        rclpy.spin_until_future_complete(
            self,
            send_future,
            timeout_sec=timeout_sec,
        )

        if not send_future.done():
            raise TimeoutError(
                'MoveIt goal acceptance timed out. '
                'Acceptance state is uncertain.'
            )

        goal_handle = send_future.result()

        if goal_handle is None or not goal_handle.accepted:
            raise RuntimeError('MoveIt arm goal rejected')

        self.get_logger().info('MoveIt arm goal accepted')

        result_future = goal_handle.get_result_async()

        rclpy.spin_until_future_complete(
            self,
            result_future,
            timeout_sec=timeout_sec,
        )

        if not result_future.done():
            self.get_logger().error(
                'MoveIt arm goal timed out. '
                'Requesting cancellation.'
            )

            cancel_future = goal_handle.cancel_goal_async()

            rclpy.spin_until_future_complete(
                self,
                cancel_future,
                timeout_sec=5.0,
            )

            if not cancel_future.done():
                raise TimeoutError(
                    'MoveIt cancellation response timed out. '
                    'Arm motion state is uncertain.'
                )

            cancel_response = cancel_future.result()

            if (
                cancel_response is None
                or not cancel_response.goals_canceling
            ):
                raise RuntimeError(
                    'MoveIt cancellation was not confirmed. '
                    'Arm motion state is uncertain.'
                )

            rclpy.spin_until_future_complete(
                self,
                result_future,
                timeout_sec=5.0,
            )

            if not result_future.done():
                raise TimeoutError(
                    'MoveIt cancellation was accepted, but no '
                    'final action result arrived. '
                    'Arm motion state is uncertain.'
                )

            raise TimeoutError(
                'MoveIt goal timed out; cancellation requested '
                'and final action result received.'
            )

        action_result = result_future.result()

        if action_result is None:
            raise RuntimeError('MoveIt returned no action result')

        if action_result.status != GoalStatus.STATUS_SUCCEEDED:
            raise RuntimeError(
                'MoveIt action failed with status '
                f'{action_result.status}'
            )

        result = action_result.result

        if result.error_code.val != MoveItErrorCodes.SUCCESS:
            raise RuntimeError(
                'MoveIt planning/execution failed with code '
                f'{result.error_code.val}'
            )

        self.get_logger().info(
            f'MoveIt arm goal succeeded ({mode})'
        )

        return result



    def verify_controller_state(
        self,
        controller,
        expected_positions=None,
        observation_sec=2.0,
        position_tolerance=0.01,
        velocity_tolerance=0.001,
    ):
        """Verify controller feedback and stationary joint state."""

        if controller == 'arm':
            names = self.arm_joint_names
            topic = '/arm_controller/controller_state'
        elif controller == 'gripper':
            names = self.gripper_joint_names
            topic = '/gripper_controller/controller_state'
        else:
            raise ValueError('Unknown controller')

        for value in (
            observation_sec,
            position_tolerance,
            velocity_tolerance,
        ):
            if not math.isfinite(value):
                raise ValueError('Verification parameters must be finite')

        if (
            observation_sec <= 0
            or position_tolerance <= 0
            or velocity_tolerance <= 0
        ):
            raise ValueError('Verification parameters must be positive')

        if expected_positions is not None:
            if set(expected_positions) != set(names):
                raise ValueError('Expected joint names do not match')

            if not all(
                math.isfinite(value)
                for value in expected_positions.values()
            ):
                raise ValueError('Non-finite expected position')

        samples = []

        subscription = self.create_subscription(
            JointTrajectoryControllerState,
            topic,
            lambda msg: samples.append(msg),
            10,
        )

        try:
            deadline = time.monotonic() + observation_sec

            while time.monotonic() < deadline:
                rclpy.spin_once(self, timeout_sec=0.1)

        finally:
            self.destroy_subscription(subscription)

        if len(samples) < 5:
            raise RuntimeError(
                f'Insufficient {controller} controller feedback'
            )

        states = []
        max_velocity = 0.0

        for sample in samples:
            if set(sample.joint_names) != set(names):
                raise RuntimeError('Unexpected controller joint names')

            if len(sample.feedback.positions) != len(names):
                raise RuntimeError('Invalid position feedback')

            if len(sample.feedback.velocities) != len(names):
                raise RuntimeError('Invalid velocity feedback')

            state = dict(zip(
                sample.joint_names,
                sample.feedback.positions,
            ))

            if not all(
                math.isfinite(value)
                for value in state.values()
            ):
                raise RuntimeError('Non-finite joint position')

            if not all(
                math.isfinite(value)
                for value in sample.feedback.velocities
            ):
                raise RuntimeError('Non-finite joint velocity')

            states.append(state)

            max_velocity = max(
                max_velocity,
                *(abs(value) for value in sample.feedback.velocities),
            )

        max_drift = max(
            abs(state[name] - states[0][name])
            for state in states
            for name in names
        )

        if (
            max_velocity >= velocity_tolerance
            or max_drift >= position_tolerance
        ):
            raise RuntimeError(
                f'{controller} is not stationary: '
                f'velocity={max_velocity:.6f}, '
                f'drift={max_drift:.6f}'
            )

        latest = states[-1]

        if expected_positions is not None:
            max_error = max(
                abs(latest[name] - expected_positions[name])
                for name in names
            )

            if max_error > position_tolerance:
                raise RuntimeError(
                    f'{controller} position mismatch: '
                    f'max_error={max_error:.6f}'
                )

        self.get_logger().info(
            f'{controller} controller state verified: '
            f'{len(samples)} samples, '
            f'max_velocity={max_velocity:.9f}, '
            f'max_drift={max_drift:.9f}'
        )

        return latest




    def wait_for_controller_settle(
        self,
        controller,
        expected_positions,
        max_wait_sec=10.0,
        observation_sec=1.0,
        position_tolerance=0.001,
        velocity_tolerance=0.001,
    ):
        """Wait for verified stationary feedback within a time limit."""

        if not math.isfinite(max_wait_sec) or max_wait_sec <= 0:
            raise ValueError('Invalid settling timeout')

        if not math.isfinite(observation_sec) or observation_sec <= 0:
            raise ValueError('Invalid observation duration')

        deadline = time.monotonic() + max_wait_sec
        last_error = None

        while True:
            remaining = deadline - time.monotonic()

            if remaining < observation_sec:
                break

            try:
                return self.verify_controller_state(
                    controller=controller,
                    expected_positions=expected_positions,
                    observation_sec=observation_sec,
                    position_tolerance=position_tolerance,
                    velocity_tolerance=velocity_tolerance,
                )

            except RuntimeError as error:
                last_error = error

                self.get_logger().warning(
                    f'{controller} not yet settled: {error}'
                )

        raise TimeoutError(
            f'{controller} did not settle within '
            f'{max_wait_sec:.1f} seconds. '
            f'Last verification error: {last_error}'
        )


    def run_coordination_test(self):
        """Run a small, sequential arm-and-gripper simulation test."""

        arm_start_target = [0.12, 0.07, -0.07, 0.0, 0.0]
        arm_test_target = [0.10, 0.06, -0.06, 0.0, 0.0]

        gripper_start_openness = 0.90
        gripper_test_openness = 0.95

        arm_start_expected = dict(zip(
            self.arm_joint_names,
            arm_start_target,
        ))

        gripper_start_expected = joint_positions(
            gripper_start_openness
        )

        self.get_logger().info(
            'Starting coordinated simulation test'
        )

        # Stage 1: Confirm initial robot configuration.
        self.wait_for_controller_settle(
            'arm',
            expected_positions=arm_start_expected,
            position_tolerance=0.01001,
        )

        self.wait_for_controller_settle(
            'gripper',
            expected_positions=gripper_start_expected,
            position_tolerance=0.001,
        )

        # Stage 2: Open the gripper slightly.
        self.get_logger().info('Stage 2: Opening gripper')

        trajectory = self.generate_gripper_trajectory(
            gripper_start_openness,
            gripper_test_openness,
        )

        self.execute_gripper_trajectory(trajectory)

        self.wait_for_controller_settle(
            'gripper',
            expected_positions=joint_positions(
                gripper_test_openness
            ),
            position_tolerance=0.001,
        )

        # Stage 3: Move the arm to a nearby configuration.
        self.get_logger().info('Stage 3: Moving arm')

        arm_goal = self.generate_arm_goal(
            arm_test_target,
            execute=True,
        )

        self.execute_arm_goal(arm_goal, timeout_sec=45.0)

        self.wait_for_controller_settle(
            'arm',
            expected_positions=dict(zip(
                self.arm_joint_names,
                arm_test_target,
            )),
            position_tolerance=0.01001,
        )

        # Stage 4: Close the gripper to its starting openness.
        self.get_logger().info('Stage 4: Closing gripper')

        trajectory = self.generate_gripper_trajectory(
            gripper_test_openness,
            gripper_start_openness,
        )

        self.execute_gripper_trajectory(trajectory)

        self.wait_for_controller_settle(
            'gripper',
            expected_positions=gripper_start_expected,
            position_tolerance=0.001,
        )

        # Stage 5: Return arm to its starting target.
        self.get_logger().info('Stage 5: Returning arm')

        arm_goal = self.generate_arm_goal(
            arm_start_target,
            execute=True,
        )

        self.execute_arm_goal(arm_goal, timeout_sec=45.0)

        self.wait_for_controller_settle(
            'arm',
            expected_positions=arm_start_expected,
            position_tolerance=0.01001,
        )

        self.get_logger().info(
            'Coordinated simulation test completed successfully'
        )

        return True


    def check_connections(self):
        """Check action server availability without moving the robot."""

        self.get_logger().info(
            'Checking MoveIt arm action server...'
        )

        arm_ready = self.move_group_client.wait_for_server(
            timeout_sec=10.0
        )

        self.get_logger().info(
            'Checking gripper action server...'
        )

        gripper_ready = self.gripper_client.wait_for_server(
            timeout_sec=10.0
        )

        self.get_logger().info(
            f'MoveIt arm server available: {arm_ready}'
        )

        self.get_logger().info(
            f'Gripper server available: {gripper_ready}'
        )

        return arm_ready and gripper_ready


def main(args=None):
    rclpy.init(args=args)

    node = PickPlaceCoordinator()

    try:
        ready = node.check_connections()

        if ready:
            node.get_logger().info(
                'Coordinator ready for future integration tests'
            )
        else:
            node.get_logger().error(
                'One or more action servers are unavailable'
            )

    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
