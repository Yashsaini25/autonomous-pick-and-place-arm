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

The last read-only check found the gripper closed and the cube stationary
about 23.408 mm above the support at −2.193° yaw. The shared MoveIt scene
still contains an older seated cube pose. The support matches Gazebo.
Remeasure the live state before using any of these observations.

A private collision preview found a 19.792 mm initial descent with
4.712 mm of modeled inspection clearance, followed by a short descent
to 0.698 mm of modeled release clearance. Opening and upward retreat
passed against hypothetical touchdown poses. Direct interpolation from
pre-grasp to ready collided. The archived pre-grasp transit reversed at
half speed passed against the same hypothetical poses. The checks cover
geometry only. Recovery has not been executed and must be replanned from
fresh measurements at each stage, especially after opening.

## Next step

Obtain explicit approval before commanding recovery motion or synchronizing
the shared MoveIt scene. Once recovery is complete, validate measured-pose
picks at several positions with cube yaw initially controlled. Then add
transfer to a fixed destination and verify release and return to ready.
Keep the existing controllers and saved pickup as a reference.
