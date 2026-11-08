cmake_minimum_required(VERSION 3.8)
project(six_dof_robot_description)

find_package(ament_cmake REQUIRED)

install(
  DIRECTORY urdf meshes launch config
  DESTINATION share/${PROJECT_NAME}
)


install(
  PROGRAMS
    scripts/gripper_fourbar.py
    scripts/gripper_joint_state_node.py
    scripts/arm_preview_joint_states.py
  DESTINATION lib/${PROJECT_NAME}
)

ament_package()
