from moveit_configs_utils import MoveItConfigsBuilder
from moveit_configs_utils.launches import generate_move_group_launch
from robot_arm_control.mass_profile import apply as apply_mass_profile
from robot_arm_control.actuator_profile import apply as apply_actuator_profile


def generate_launch_description():
    moveit_config = (
        MoveItConfigsBuilder(
            "robotic_arm_assembly",
            package_name="six_dof_robot_moveit_config",
        )
        .robot_description(
            file_path="config/Robotic Arm Assembly.urdf.xacro"
        )
        .robot_description_semantic(
            file_path="config/Robotic Arm Assembly.srdf"
        )
        .to_moveit_configs()
    )
    moveit_config.robot_description['robot_description'] = apply_actuator_profile(apply_mass_profile(
        moveit_config.robot_description['robot_description']))
    moveit_config.robot_description['use_sim_time'] = True
    return generate_move_group_launch(moveit_config)
