from pathlib import Path

from ament_index_python.packages import get_package_share_directory

from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription, TimerAction, SetEnvironmentVariable
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node


def generate_launch_description():

    share = Path(
        get_package_share_directory('six_dof_robot_description')
    )

    urdf_path = share / 'urdf' / 'robot_gazebo.urdf'
    controller_path = share / 'config' / 'controllers.yaml'

    robot_description = urdf_path.read_text()

    robot_description = robot_description.replace(
        '$(find six_dof_robot_description)/config/controllers.yaml',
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
    ])
