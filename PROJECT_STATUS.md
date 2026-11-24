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

MoveIt was brought up with the standard `move_group.launch.py` and
`allow_trajectory_execution:=false`. The `/move_group` node appeared and
`/get_planning_scene` responded. The restore command synced the three
objects. Independent readback found 0.000 mm position difference between
Gazebo and MoveIt at each pose below, with matching orientations. The
shared MoveIt scene contains these three collision objects. Its ground
collision object is absent.

| Collision object | World XYZ (m) | Yaw |
| --- | --- | --- |
| `pick_cube_01` | `(0.070461393, 0.141004210, 0.049999421)` | −2.500000° |
| `pick_cube_support_01` | `(0.070461393, 0.141004210, 0.020000000)` | 0° |
| `place_cube_support_01` | `(0.135000000, 0.070000000, 0.020000000)` | 0° |

The measured-pick preview succeeded from live joint feedback. It reported
stage durations of 10.136 s for transit, 18.0 s for descent, 4.0 s for
closure, 8.0 s for initial lift, and 18.0 s for extra lift. The separate
saved-runner start comparison failed its 0.002 rad tolerance by measuring
a maximum error of 0.099929667 rad. The measured planner accepts the live
start, and the saved runner still requires the saved start pose.

The approved arm-only return used the 14-waypoint, 1.249 s trajectory with
a 0.010000 rad maximum joint step. Immediately before sending it, all 81
sampled states passed against the cube, both supports, and the standard
ground in a private collision scene. The direct `FollowJointTrajectory`
goal on `/arm_controller/follow_joint_trajectory` succeeded with code 0.
MoveIt execution stayed disabled. Maximum controller tracking error was
0.009130 rad across 39 feedback samples, below the 0.02 rad stop limit.

Fresh arm joint feedback was `(0.099474007, 0.059120262, -0.060592113,
-0.000228381, 0.001573180)` rad, within 0.000662 rad of the saved start.
This passed the 0.002 rad joint tolerance. The gripper stayed open. Gazebo
reported 0.000 mm maximum position displacement for each of the three
objects and matching final orientations. No stop condition occurred.

The saved runner's read-only start checks on the shared scene returned
`Expected ground, cube and cube support in scene`. The ground collision
object is the missing prerequisite. The same checks passed on a private
copy with the standard ground included. The pick was not executed.

The restore command and SDF provenance are in the
[scene restore notes](experiments/yaw_sweep/2026-11-24_scene_restore/README.md).

## Next step

Obtain approval to add the standard ground collision object to the shared
MoveIt scene. Then verify the full saved-runner start check from fresh
feedback. Obtain separate approval before executing the pick.
