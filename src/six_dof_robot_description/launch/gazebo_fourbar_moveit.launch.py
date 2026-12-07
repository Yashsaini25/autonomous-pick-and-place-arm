import os
from pathlib import Path
import xml.etree.ElementTree as ET

from ament_index_python.packages import get_package_share_directory

from launch import LaunchDescription
from launch.actions import (
    IncludeLaunchDescription,
    SetEnvironmentVariable,
    TimerAction,
)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from robot_arm_control.mass_profile import apply as apply_mass_profile
from robot_arm_control.actuator_profile import apply as apply_actuator_profile, apply_velocity


def build_robot_descriptions():
    share = Path(
        get_package_share_directory('six_dof_robot_description')
    )

    urdf_path = share / 'urdf' / 'robot_fourbar_moveit_gazebo.urdf'
    controller_path = share / 'config' / 'controllers_fourbar_test.yaml'

    gazebo_description = apply_velocity(apply_actuator_profile(apply_mass_profile(urdf_path.read_text())))

    controller_profile = os.environ.get('ROBOT_CONTROLLER_PROFILE', 'reference')
    if controller_profile != 'reference':
        if controller_profile != 'gain-0.2' or os.environ.get('ROBOT_ACTUATOR_PROFILE') != 'provisional':
            raise ValueError(f'Invalid controller experiment: {controller_profile}')
        model = ET.fromstring(gazebo_description)
        plugin = model.find("gazebo/plugin[@name='gz_ros2_control::GazeboSimROS2ControlPlugin']")
        if plugin is None or plugin.find('position_proportional_gain') is not None:
            raise ValueError('Expected the unmodified Gazebo controller plugin')
        ET.SubElement(plugin, 'position_proportional_gain').text = '0.2'
        gazebo_description = ET.tostring(model, encoding='unicode')

    # Resolve controller configuration without changing the URDF file.
    gazebo_description = gazebo_description.replace(
        '/home/yash/autonomous_pick_place_ws/src/'
        'six_dof_robot_description/config/controllers_fourbar_test.yaml',
        str(controller_path)
    )

    # Gazebo applies the spawn pose to its model. TF must include that pose
    # explicitly, while keeping the ros2_control metadata used by the plugin.
    # Copy only the planning model's world origin; do not shift the spawn URDF.
    planning_model = ET.fromstring(
        (share / 'urdf' / 'robot_fourbar_moveit.urdf').read_text()
    )
    tf_model = ET.fromstring(gazebo_description)
    planning_origin = planning_model.find("joint[@name='world_joint']/origin")
    tf_origin = tf_model.find("joint[@name='world_joint']/origin")
    if planning_origin is None or tf_origin is None:
        raise ValueError('Both robot models must define world_joint/origin')
    tf_origin.attrib.clear()
    tf_origin.attrib.update(planning_origin.attrib)
    robot_description = ET.tostring(tf_model, encoding='unicode')
    return gazebo_description, robot_description, controller_path


def generate_launch_description(robot_mode='spawn'):
    if robot_mode not in ('spawn', 'description', 'controllers'):
        raise ValueError(f'Unknown robot launch mode: {robot_mode}')
    gazebo_description, robot_description, controller_path = build_robot_descriptions()
    share = controller_path.parent.parent
    robot_state_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        parameters=[{
            'robot_description': ParameterValue(
                robot_description, value_type=str
            ),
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

    if robot_mode == 'description':
        return LaunchDescription([robot_state_publisher, clock_bridge])

    spawn_robot = Node(
        package='ros_gz_sim',
        executable='create',
        arguments=[
            '-world', 'empty',
            '-name', 'robotic_arm',
            '-z', '0.05',
        ],
        # Spawn from the original model, independently of the shifted TF model.
        parameters=[{
            'string': ParameterValue(gazebo_description, value_type=str),
        }],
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

    controller_timers = [
        TimerAction(period=delay, actions=[controller_spawner(name)])
        for delay, name in (
            (10.0, 'joint_state_broadcaster'),
            (12.0, 'arm_controller'),
            (14.0, 'gripper_controller'),
        )
    ]
    if robot_mode == 'controllers':
        return LaunchDescription(controller_timers)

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

        *controller_timers,
    ])
