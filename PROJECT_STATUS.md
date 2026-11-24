# Project status

Read this file when resuming the project in a fresh session. Before each
authorized push, update the verified results, the remaining work, and the
next step. Use Git history for the full list of changes.

## Working in Gazebo

- The project uses ROS 2 Lyrical, Gazebo, MoveIt 2, and ros2_control. The
  MoveIt planning group is `arm` and its tool frame is `grasp_contact`.
- The saved pick approaches a 20 mm cube on a 40 mm high support, descends
  40 mm, closes the gripper, and lifts the cube 5 mm plus another 20 mm.
- The reset lowers the cube to its 5 mm release height, opens the gripper,
  synchronizes the settled Gazebo pose to MoveIt, retreats to pre-grasp, and
  plans the return to the saved initial joints.
- The saved pick expects the cube center near
  `(0.0704614, 0.1410042, 0.0500000)` m in `world`, within 0.30 mm.
  It also expects the saved initial arm pose and an open gripper.

## Verified results

- The saved Gazebo pick and reset completed an uninterrupted run with the
  faster pre-grasp transit, faster return, and endpoint settling checks.
  The cube rose about 25 mm and settled about 0.165 mm from the saved center.
- The measured pick planner reads the Gazebo cube pose, plans transit with
  MoveIt, and checks descent, closing, and both lifts in a private collision
  scene. A collision-free preview does not establish that the fingers will
  hold. The runner uses measured cube travel before continuing past 5 mm.
- The yaw experiments recorded three completed full lifts at −2° and −2.5°
  cube yaw. A 0° trial slipped. The −4° Batch 2 trial stopped during the
  extra lift at the support footprint check, with the cube still held.
  The preview grid produced jaw yaws from −3.00° to −1.52° at the saved
  center. These trials do not establish a continuous success window.
  See [the yaw sweep report](experiments/yaw_sweep/summary.md).
- The active model and forward kinematics show that joint 5 rotates about
  the modeled jaw axis. With joints 1–4 fixed, it moves the offset tool point
  and changes the tool approach without steering the jaw axis itself.

## Current simulator state and recovery

After the VM restart, Gazebo contained the arm and ground. The arm and
gripper controllers and joint state broadcaster were active. The arm
was at zero and the gripper was open. The three archived scene objects
were restored and independently verified in Gazebo. The cube settled at
`(0.070461393, 0.141004210, 0.049999421)` m with yaw −2.500000°.
The arm remained at zero, up to 0.09993 rad from the saved pick's start.

MoveIt was absent from the ROS graph. Scene sync and the plan-only pick
require its planning-scene service. The restore command, SDF provenance,
and readback are in the [scene restore notes](experiments/yaw_sweep/2026-11-24_scene_restore/README.md).

## Next step

When MoveIt is available, rerun the restore command to sync the verified
Gazebo objects and run the measured pick's plan-only preview from the live
joint state. Obtain explicit approval before commanding any arm motion.
