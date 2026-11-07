# File selection and relocation

Source: `/home/yash/robot_ws/src`. The original files were copied, never moved.
Current on-disk edits were included, including controller settings and robot_2.urdf.

## Included

- six_dof_robot_description: CMakeLists.txt, package.xml, meshes/, launch/,
  config/, urdf/robot_2.urdf, and urdf/robot_2_moveit.urdf.
- six_dof_robot_moveit_config: current package files and .setup_assistant,
  excluding .bak files.
- robot_arm_control: current Python package, metadata, and existing tests.

## Left in the original workspace

- my_robot_package: ROS learning examples (publishers, subscribers, calculator,
  motor and action examples).
- my_robot_interfaces: action definition used by the practice package; none of
  the three selected project packages reference it.
- 6-DOF-Robotic-Arm: older CAD exports and backups, not referenced by current launches.
- Nested Robotic Arm Assembly and Robotic Arm Assembly_2 CAD exports inside the
  description package: current model mesh references use the top-level meshes/.
- robot.urdf, robot_1.urdf, *.before_*, *.backup, *.gripper_backup and *.bak:
  not used by current launch files or the current MoveIt xacro.
- Existing Git metadata, workspace build/, install/, log/, and Python caches.

These selections are based on current file references, not filename age alone.
Older material is preserved in the source workspace if needed later.

## Changes made only in the copy

Gazebo now locates ros_gz_sim through the ROS package index, spawns from the
published /robot_description, and resolves mesh resources from this workspace.
The Gazebo controller YAML path in robot_2.urdf uses xacro package lookup instead
of an absolute path to the original workspace. Other package behavior is copied.

A successful build does not establish that Gazebo, MoveIt, or physical robot
motion works end to end; those require runtime validation.
