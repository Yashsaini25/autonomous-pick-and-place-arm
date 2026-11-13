from pathlib import Path

from ament_index_python.packages import get_package_share_directory

from launch import LaunchDescription
from launch.actions import (
    IncludeLaunchDescription,
    SetEnvironmentVariable,
    TimerAction,
)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node


def generate_launch_description():

    share = Path(
        get_package_share_directory('six_dof_robot_description')
    )

    urdf_path = share / 'urdf' / 'robot_fourbar_moveit_gazebo.urdf'
    controller_path = share / 'config' / 'controllers_fourbar_test.yaml'

    robot_description = urdf_path.read_text()

    # Resolve controller configuration without changing the URDF file.
    robot_description = robot_description.replace(
        '/home/yash/autonomous_pick_place_ws/src/'
        'six_dof_robot_description/config/controllers_fourbar_test.yaml',
        str(controller_path)
    )

    robot_state_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        parameters=[{
            'robot_description': robot_description,
            'use_sim_time': True,
        }],
        output='screen',
    )

    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            str(
                Path(get_package_share_directory('ros_gz_sim'))
                / 'launch'
                / 'gz_sim.launch.py'
            )
        ),
        launch_arguments={
            'gz_args': '-r empty.sdf',
        }.items(),
    )

    clock_bridge = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        arguments=[
            '/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock'
        ],
        output='screen',
    )

    spawn_robot = Node(
        package='ros_gz_sim',
        executable='create',
        arguments=[
            '-world', 'empty',
            '-topic', '/robot_description',
            '-name', 'robotic_arm',
            '-z', '0.05',
        ],
        output='screen',
    )

    def controller_spawner(name):
        return Node(
            package='controller_manager',
            executable='spawner',
            arguments=[
                name,
                '--controller-manager', '/controller_manager',
                '--param-file', str(controller_path),
                '--controller-manager-timeout', '60',
            ],
            output='screen',
        )

    return LaunchDescription([
        SetEnvironmentVariable(
            name='GZ_SIM_RESOURCE_PATH',
            value=str(share.parent),
        ),

        robot_state_publisher,
        gazebo,
        clock_bridge,

        TimerAction(
            period=5.0,
            actions=[spawn_robot],
        ),

        TimerAction(
            period=10.0,
            actions=[
                controller_spawner('joint_state_broadcaster')
            ],
        ),

        TimerAction(
            period=12.0,
            actions=[
                controller_spawner('arm_controller')
            ],
        ),

        TimerAction(
            period=14.0,
            actions=[
                controller_spawner('gripper_controller')
            ],
        ),
    ])
