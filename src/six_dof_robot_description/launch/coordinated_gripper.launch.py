from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():

    share = Path(
        get_package_share_directory('six_dof_robot_description')
    )

    urdf = (
        share / 'urdf' / 'robot_gripper_corrected.urdf'
    ).read_text()

    return LaunchDescription([

        Node(
            package='robot_state_publisher',
            executable='robot_state_publisher',
            parameters=[{'robot_description': urdf}],
            output='screen'
        ),

        Node(
            package='six_dof_robot_description',
            executable='arm_preview_joint_states.py',
            output='screen'
        ),

        Node(
            package='six_dof_robot_description',
            executable='gripper_joint_state_node.py',
            output='screen'
        ),

        Node(
            package='rviz2',
            executable='rviz2',
            output='screen'
        )

    ])
