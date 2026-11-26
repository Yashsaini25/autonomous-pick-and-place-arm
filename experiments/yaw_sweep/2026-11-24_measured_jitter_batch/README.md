# Fixed measured-pose jitter batch

## Initial interrupted attempt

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

## Read-only checks before the requested resume

The held-state check measured 0.012242 mm of cube translation and
0.007797° of orientation change from the stopped-state record. The
maximum gripper tracking error was 0.000550430 rad and the maximum
arm error against the recorded held pose was 2.78 × 10⁻¹⁶ rad.
The temporary pose readback check now compares normalized quaternions
by angular distance, with 0.01° tolerance and sign invariance.
[Held-state errors by joint](resume_held_check.json)

| Operation | Interpolation or request | Waypoints | Duration (sim s) |
| --- | --- | ---: | ---: |
| Extra lift | Position-only linear | 361 | 18.000 |
| Carry | Quintic | 78 | 7.663 |
| Placement descent | Cubic | 401 | 20.000 |
| Release | Cubic | 81 | 4.000 |
| 40 mm retreat | Cubic | 221 | 7.333 |
| OMPL return | Quintic | 77 | 8.040 |
| Cube reset | Validated Gazebo pose request, unsent | | |

The extra lift used the corrected linear validator. The remaining
controller trajectory forms passed the sampled validation for the
dry route, and the reset payload and saved-start collision check
passed. Both plan-only MoveIt requests succeeded.
[Trajectory dry run and sampled checks](trajectory_type_dry_run.json)

| Preview | Minimum sampled finger–cube separation (mm) | Result |
| --- | ---: | --- |
| Saved zero-jitter approach with open gripper | 14.410 | Pass |
| Saved zero-jitter approach with pre-close | 14.539 | Pass |
| Cycle 1 | 2.287 | Pass |
| Cycle 2 | 0.644 | Pass |
| Cycle 3 | 2.033 | Pass |
| Cycle 4 | 1.595 | Pass |
| Cycle 5 | 15.770 | Pass |
| Cycle 6 | 0.486 | Pass |
| Cycle 7 | 0.808 | Pass |
| Cycle 8 | 1.976 | Pass |
| Cycle 9 | 15.770 | Pass |
| Cycle 10 | 1.710 | Pass |

The clearance metric is the sampled separating-axis bound used by the
planner. Cycle 1's earlier preview had 0.247 mm clearance and this
preview used a different transit for the same pose and heading. The
earlier value was lower than any of the ten fresh previews. Six
MoveIt plan-only requests returned code 99999 across cycles 3, 7,
and 10. All three cycles subsequently obtained valid previews. No
cycle target or live scene was changed during preview.
[Clearances and candidate details](approach_clearances.jsonl)

Immediately before resuming, the cube was 0.044469 mm from the original
stopped-state pose, with 0.028320° of orientation drift. The peak
gripper error was still 0.000550439 rad, and the arm was within
3.89 × 10⁻¹⁶ rad of the held joints.
[Repeat held-state readback](resume_held_final_check.json)

## Completed batch

Cycle 1 resumed from the held pose at the original 18.0 s extra lift.
Its result is marked “paused between lifts (wrapper validator bug)”.
The initial closure and 5 mm lift were not repeated. Cycle 1 passed both
the completed lift and the saved-start check, so the wrapper proceeded
through the original schedule. The historical completion figures in
the initial-attempt section were superseded by this run.

Nine of ten completed cycles passed the measured pick and placement.
Both rates are 90%, with Wilson 95% intervals of 59.58–98.21%.
Cycle 2 rose only 0.022 mm on the measured first lift. The cube remained
seated 0.079 mm from its setup pose. The approved reopen, retreat,
return, and reset finished successfully. The monitor switched by jaw
gap on every trial and never tripped. All 20 setup and reset pose
requests had confirmed Gazebo replies and independent pose checks.

The nine successful placements had mean XY error 0.178 mm, maximum
0.326 mm, and a minimum footprint margin of 15.705 mm. Cycle 6 had
the smallest clearance of the fresh previews, 0.486 mm, and passed.
Cycle 2 was the sole failed pick at 0.644 mm preview clearance. The
record does not locate a physical clearance cutoff or isolate the
effects of X, Y, yaw, and planner route. The monitor measured tracking
and could not distinguish cycle 2's insufficient grip from the other
closures. Each jitter combination was exercised once.

The 1.5× pre-grasp, retreat, and OMPL return reached a maximum
tracking error of 0.013361 rad across the batch. No speed fallback
was needed. No staged-return replan was required. Six unsuccessful
MoveIt pickup requests occurred in cycles 3 and 10 before valid
plans were found. The reported wall time excluding accelerated
controller calls subtracts those measured action intervals only.
It is not a timing measurement of a separate saved-speed run.
Cycle 1 wall time is the sum of both active segments and excludes
the pause and separate preflight work.

The independent final readback confirmed the cube at the nominal
pick pose, yaw −2.500°, and both supports at their original poses.
The gripper was open within 0.000216 rad, the arm was within
0.000775 rad of saved start, and the read-only start check passed.

- [Final per-cycle results, timings, and tracking](batch_summary.csv)
- [Completed-cycle statistics](batch_summary.json)
- [Cycle 1 resumed record](cycle_01_resume/results.json)
- [Independent final readback](final_readback.json)
