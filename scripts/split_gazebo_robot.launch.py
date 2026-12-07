"""Launch the project's robot, bridge and controllers against an existing server."""

from importlib.util import module_from_spec, spec_from_file_location
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.substitutions import LaunchConfiguration


def load_robot_launch():
    share = Path(get_package_share_directory('six_dof_robot_description'))
    path = share / 'launch' / 'gazebo_fourbar_moveit.launch.py'
    spec = spec_from_file_location('original_robot_launch', path)
    original = module_from_spec(spec)
    spec.loader.exec_module(original)
    return original


def robot_actions(context):
    mode = LaunchConfiguration('robot_mode').perform(context)
    entities = load_robot_launch().generate_launch_description(mode).entities
    if mode != 'spawn':
        return entities
    includes = [entity for entity in entities if isinstance(entity, IncludeLaunchDescription)]
    if len(includes) != 1:
        raise RuntimeError('The robot launch changed. Review its Gazebo include before running startup.')
    return [entity for entity in entities if entity is not includes[0]]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('robot_mode', default_value='spawn',
                              choices=['spawn', 'description', 'controllers']),
        OpaqueFunction(function=robot_actions),
    ])
