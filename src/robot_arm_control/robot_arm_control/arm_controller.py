
import math

import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient

from control_msgs.action import FollowJointTrajectory
from trajectory_msgs.msg import JointTrajectoryPoint


class ArmController(Node):

    def __init__(self):
        super().__init__('arm_controller_node')

        self.joint_names = [
            'joint_1',
            'joint_2',
            'joint_3',
            'joint_4',
            'joint_5'
        ]

        # Initial conservative limits in degrees.
        # Replace these with verified URDF joint limits later.
        self.joint_limits = [
            (-90.0, 90.0),
            (-90.0, 90.0),
            (-90.0, 90.0),
            (-90.0, 90.0),
            (-90.0, 90.0)
        ]

        self.action_client = ActionClient(
            self,
            FollowJointTrajectory,
            '/arm_controller/follow_joint_trajectory'
        )

        self.get_logger().info('Python arm controller ready')

    def move_arm(self, angles_degrees):

        # Validate joint limits.
        for i, angle in enumerate(angles_degrees):
            lower, upper = self.joint_limits[i]

            if not lower <= angle <= upper:
                self.get_logger().error(
                    f'{self.joint_names[i]}: {angle} degrees '
                    f'is outside limits ({lower}, {upper})'
                )
                return False

        # Convert degrees to radians.
        positions = [
            math.radians(angle)
            for angle in angles_degrees
        ]

        self.get_logger().info(
            f'Target angles (degrees): {angles_degrees}'
        )

        self.get_logger().info(
            f'Target positions (radians): {positions}'
        )

        if not self.action_client.wait_for_server(timeout_sec=10.0):
            self.get_logger().error('Trajectory server unavailable')
            return False

        goal = FollowJointTrajectory.Goal()

        goal.trajectory.joint_names = self.joint_names

        point = JointTrajectoryPoint()
        point.positions = positions
        point.time_from_start.sec = 4

        goal.trajectory.points.append(point)

        future = self.action_client.send_goal_async(goal)

        rclpy.spin_until_future_complete(self, future)

        goal_handle = future.result()

        if not goal_handle or not goal_handle.accepted:
            self.get_logger().error('Trajectory rejected')
            return False

        self.get_logger().info('Trajectory accepted')

        result_future = goal_handle.get_result_async()

        rclpy.spin_until_future_complete(self, result_future)

        result = result_future.result().result

        if result.error_code == 0:
            self.get_logger().info('Arm reached target successfully!')
            return True

        self.get_logger().error(
            f'Movement failed: {result.error_string}'
        )
        return False


def main(args=None):

    rclpy.init(args=args)

    node = ArmController()

    print('\n===== ROBOT ARM CONTROL =====')
    print('Enter joint angles in degrees.')
    print('Enter q to quit.\n')

    try:
        while rclpy.ok():

            angles = []

            for i in range(5):

                value = input(
                    f'Enter {node.joint_names[i]} angle: '
                ).strip()

                if value.lower() == 'q':
                    return

                try:
                    angle = float(value)
                except ValueError:
                    print('Invalid input. Please enter a number.\n')
                    break

                angles.append(angle)

            if len(angles) != 5:
                continue

            node.move_arm(angles)
            print()

    except KeyboardInterrupt:
        pass

    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()

