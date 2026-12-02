# Model and joint-limit audit

The current MoveIt parameter robot_description and semantic description canonicalize identically to the source MoveIt URDF and SRDF. The MoveIt process AMENT_PREFIX_PATH puts this workspace before /home/yash/robot_ws and /opt/ros/lyrical. The prior standalone checker sourced only the ROS underlay; sourcing the workspace overlay resolves the current package mesh files.

Five formerly unresolved package URIs are `package://six_dof_robot_description/meshes/guide_left.stl`, `guide_right.stl`, `gear_1.stl`, `gear_2.stl`, and `gripper_servo_fixed.stl`. All occur as visual and collision meshes in the MoveIt URDF; all five files exist in this workspace. The Gazebo URDF has no collision mesh element for those links. Finger collision shapes are boxes. The overlay controls have no mesh-load errors.

Captured private-scene padding values are 0 and scales 1. The captured ACM has 13 named entries; base_link/link_5 and link_1/link_5 are disallowed, while finger_1/link_5 is allowed as an SRDF Never pair. The exact historical private ACM is unavailable. Valid/invalid controls and two recorded sample-10 states agree between the Python production checker and C++ checker; this is sampled agreement, not proof across all possible states.

| Joint | Lower rad (deg) | Upper rad (deg) | Velocity rad/s | MoveIt effort | Gazebo effort |
|---|---:|---:|---:|---:|---:|
| joint_1 | -1.5708 (-90.00°) | 1.5708 (90.00°) | 0.5 | 1.0 | 10.0 |
| joint_2 | -0.3491 (-20.00°) | 0.7854 (45.00°) | 0.5 | 10.0 | 10.0 |
| joint_3 | -1.3090 (-75.00°) | 1.3090 (75.00°) | 0.5 | 1.0 | 1.0 |
| joint_4 | -0.7854 (-45.00°) | 0.7854 (45.00°) | 0.5 | 1.0 | 1.0 |
| joint_5 | -1.5708 (-90.00°) | 1.5708 (90.00°) | 0.5 | 1.0 | 1.0 |

All five origins, axes, parents, children, position limits and velocities match between the source variants and the live robot-state-publisher joint entries. MoveIt YAML has velocity 0.5 and acceleration 1.0 for each arm joint, with no position or effort override. The ros2_control source lists position commands and position/velocity feedback with no explicit per-joint min/max parameters. `gz sdf -p` conversion of the Gazebo source preserves the limits in the table. The live Gazebo world export has an unresolved robot include and is not an expanded active model, so active Gazebo limits are not independently established by that export.

The pickup algorithm further caps J2 at 41.96° for IK and 42° in trajectory checks. Full pickup/carry planning at 42.5°, 42.62°, 42.77° and 44.11° demonstrates that the software cap excludes some solutions within the existing URDF range. It does not establish safe physical travel. The user states these joint limits were manually approximated, not measured.

SHA-256 source files:
- `src/six_dof_robot_description/urdf/robot_fourbar_moveit.urdf`: `95d424934d0db139268ebcb3cb549e515b9d61333eeee2ff267a613f73178823`
- `src/six_dof_robot_description/urdf/robot_fourbar_moveit_gazebo.urdf`: `015e795c8ec5505d3a35529dd94e7283dfd2cfcd19de7823ce0e29de005b510a`
- `src/six_dof_robot_moveit_config/config/Robotic Arm Assembly.srdf`: `57c6238148946b4b6bd6d138ffd5ab21f12bd75bd5ae5eabe3173788b4115b99`
