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

## Last verified milestone

Commit `5dbeb07` on `main` contains the 25 mm pick and controlled reset.
Gazebo verified the full lift and the cube settled 0.13 mm off center after
lowering and release. MoveIt rejected the first return path because a finger
would clip the cube. A separate checked retreat to pre-grasp cleared the cube,
and the arm returned within 0.001 rad of its saved start. That retreat is now
in the reset script and passed a dry run. The updated scripts still need one
uninterrupted live run together.

## Next step

Check the live arm, gripper, cube, and support first. The last measured state
was ready for another pick. A VM restart can change the running ROS and Gazebo
state, so check it again after reopening the VM.

With approval to command motion, run the final scripts back to back and verify
the measured lift, return joint positions, and settled cube offset. Run from
the workspace root after sourcing the existing overlay.

```bash
source install/local_setup.bash
python3 src/robot_arm_control/robot_arm_control/run_saved_pick.py &&
  python3 src/robot_arm_control/robot_arm_control/reset_pick_start.py
```

After that verification, develop picks from the cube's measured pose so the
approach can be planned for other reachable placements. Transfer and placement
at a separate destination are also pending.

Ask before changing project files, restarting Gazebo or MoveIt, editing the
live scene, or commanding robot motion. Keep the existing controller setup.
