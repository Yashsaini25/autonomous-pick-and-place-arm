# Fixed measured-pose jitter batch

Cycle 1 passed the read-only preview at the exact logged target of
−0.98 mm X, −0.97 mm Y, and −3.48° yaw. The earlier place-study
candidate selection yielded one valid +X-face pickup at a +1.5°
heading adjustment. The pre-close ramp, approach, both lifts, and
closure were planned. The transit, descent and closure also passed
sampled revalidation with the coordinated pre-close. Minimum modeled
finger–cube clearance through the approach was 0.247 mm. [Preview](cycle1_preview.json)

Gazebo confirmed the cycle 1 `set_pose` reply. Independent readback
was 0.000836 mm from the target and confirmed −3.48° yaw. The first
wrapper comparison paused on insignificant quaternion rounding. The
two position reads were identical, and the maximum absolute rotation
matrix difference was 6.94 × 10⁻¹⁸. The temporary wrapper resumed from
that verified pose without another `set_pose` call or any repeated arm
motion. [Initial comparison record](cycle_01_pose_comparison/results.json)

The 1.5× pre-grasp transit tracked within 0.012822 rad. Closure switched
at a 22.916 mm gap with the cube stationary. The first detectable cube
motion was at a 20.148 mm gap. Peak absolute gripper error was
0.034605 rad before the first cube motion and 0.002716 rad between
that sample and the stopped state. The measured first lift raised
the cube by 4.999 mm from the post-closure pose and passed.

The wrapper stopped before sending the extra 20 mm lift. It gave the
position-only trajectory to a spline validator that expected velocity
vectors, which raised a shape mismatch. The original held-cube
planner and a linear speed check subsequently passed in read-only
mode at the stopped state. The plan had 361 points, 18.000 s duration,
4.766 mm minimum modeled support clearance and 0.024627 rad/s
maximum linear-interpolation joint speed. No further goal was sent.

Gazebo read back the held cube at
`(0.069424631, 0.140129217, 0.055021954)` m, yaw −2.757°. That is
5.023 mm higher, 0.111 mm away horizontally, and +0.723° in yaw
relative to its verified setup. The arm remains at the paused lift
pose and is 0.931363 rad from the saved start at the farthest joint.
The saved reset and final start check did not run. [Stopped-state readback](stopped_state.json)

The attempted cycle took 163.21 s of active wrapper wall time,
including 10.68 s in the sped-up pre-grasp controller call. Excluding
that call leaves 152.52 s. These are two views of one run and do not
measure the same cycle run entirely at saved speed. The troubleshooting
pause between the two wrapper processes is excluded.

Neither full-pick nor pick-and-place completion was observed in the
one attempted cycle. The completion counts are 0/1 for both, with
Wilson 95% intervals of 0–79.35%. Cycle 1 got as far as the first lift.
The stop gives no evidence of a physical pickup failure at that
jitter. Cycles 2–10 were not started. There are no placement or
physical pass/fail boundary measurements. No motion-phase replan
was needed in the partial cycle.

- [Per-cycle summary](batch_summary.csv)
- [Counts and Wilson intervals](batch_summary.json)
- [Detailed cycle 1 data and trace events](cycle_01/results.json)
- [Arm controller trace](cycle_01/arm_controller.csv)
- [Gripper controller trace](cycle_01/gripper_controller.csv)
- [Gazebo pad and cube trace](cycle_01/gazebo_pad_cube.csv)
