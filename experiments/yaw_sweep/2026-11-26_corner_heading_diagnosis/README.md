# Corner jaw-heading diagnosis and position controls

## Case 5 interruption

The original wrapper recorded 170 return action-feedback samples and
then canceled when no further callback arrived within its one-second
monotonic watchdog. The action callback timestamps were not retained.
The final stored arm controller-state sample was at simulation time
16831.746 s and monotonic time 21293.798625 s. The Gazebo pose stream
had a 2.210543 s wall gap during which its simulation timestamp advanced
0.012 s. The gripper state stream showed a concurrent 2.187054 s gap
with 0.011 s simulation advance.

The controller accepted the goal at 20:13:48.870 IST and acknowledged
cancellation at 20:13:59.616 IST. The joint 3 limit clamp was logged
about 10 ms after cancellation. The controller manager was embedded in
Gazebo through `gz_ros2_control`. Its logs and MoveIt showed no restart,
and both original PIDs remained present. The kernel journal showed no
OOM or crash event in the relevant window. The minute-scale sysstat
sample at 20:10:22 had 2,039 MiB available, 1,094 MiB swap in use,
0.35 swap-in pages/s and 0 swap-out pages/s. The wrapper's minimum was
1,976 MiB. The sysstat sample also showed 4.28% CPU idle and a run queue
of 13 on four CPUs. The small Chrony wall-clock step preceded goal
acceptance and did not affect the monotonic watchdog.
The 20:20:03 sysstat sample had 2,462 MiB available and the same
amount of swap in use. The interval bracketing the stop averaged
0.72 swap-in pages/s and zero swap-out pages/s.

The streams point to a transient Gazebo or VM update pause rather than
an isolated arm action channel failure. The initiating event is
unverified. A 30-second repeat read-only check passed. Maximum gaps
were 0.051 s on both controller streams, 0.023 s on /clock, and 0.205 s
on Gazebo poses. [Historical evidence](feedback_diagnosis.json) · [Live readback](live_readback.json)

## Jaw heading selection

The measured planner orders the four horizontal cube faces by alignment
with the saved jaw axis. For each face it tests offsets of 0°, ±1.5°,
±3°, ±5°, ±7.5°, ±10°, ±12.5°, ±15°, and ±18° from the face normal.
For each offset the IK seeds are the saved grasp, the current arm,
and zero. The initial candidate needs center error at most 0.15 mm,
axis error at most 1°, and a distinct joint solution. The workflow
uses 41.96° as its joint 2 IK cap and checks against 42° during descent.

The planner searches for shallow and balanced pad contact. At its target
opening it requires 0.020–0.250 mm modeled overlap per side and at most
0.120 mm gap on the second side when the first is predicted to touch.
It validates open endpoint and closure collision checks, a coordinated
closure, both lifts, a collision-free transit, and a 40 mm descent.
Descent tilt choices are 0°, −8°, +8°, −15°, and +15°. The follow-up
wrapper additionally validates the approach and closure from the
coordinated pre-close. The place-study selector chooses the passing
candidate with the largest minimum finger-edge distance. It breaks
ties with the smallest maximum pad angle, then retains the first
enumerated candidate if both scores tie.

At the positive corner the relative 0° and −1.5° cases each had all
three seeds reach the 41.96° joint 2 cap without meeting the position
criterion. Best position residuals were 0.274 mm and 0.902 mm. The
automatic −1.5° face-heading adjustment gives +1.5° cube-minus-jaw yaw
and was the feasible automatic choice. At most other poses, aligned
0° candidates met the checks and had the best minimum edge distance.
The plan-only +0.5° relative request passed with better geometric
metrics and is between the automatic settings.
[All heading previews](heading_previews.jsonl) · [Rejected IK residuals](no_solution_residuals.json)

The sweep covered all 17 requested headings in 0.5° steps.
Requested relative yaws +0.5°, +1°, +1.5° and +2° passed the full
preview. Requested 0° and all negative settings failed the grasp IK
check before collision evaluation. The +2.5° and +3° grasp endpoints
were clear, with lift validation failing. The +3.5° and +4° settings
collided at the open and pre-closed endpoints. The +0.5° request
obtained −2.100° jaw yaw and +0.540° relative yaw, with 1.569°
maximum pad angle and 5.646 mm minimum edge distance.
[Heading metrics and collision status](heading_previews.csv)

## Recovery and automatic controls

The 14-waypoint OMPL recovery passed 97 sampled checks with the
gripper open, using 0.20 velocity and 0.40 acceleration scaling.
It ran for 1.300 s in simulation and peaked at 0.008793 rad error
with continuous feedback. Gazebo confirmed the nominal −2.5° cube
pose and the independent readback was within 0.002 mm of the
commanded position. The saved-start check passed.
[Recovery report](recovery.json)

The fixed schedule contained only original cases 7 and 8. The two
requested forced headings had no passing preview. No physical
closure was run at those headings at the failing corner.

| Original case | XY offset (mm) | Cube / jaw yaw (°) | Relative yaw (°) | Max pad angle (°) | Min edge (mm) | First / total rise (mm) | Placement XY error (mm) |
| --- | --- | --- | ---: | ---: | ---: | --- | ---: |
| 7 | 0, 0 | −1.560 / −1.560 | 0.000 | 1.030 | 6.984 | 5.001 / 24.994 | 0.061 |
| 8 | −0.97, −0.98 | −1.560 / −1.560 | 0.000 | 1.030 | 6.980 | 5.002 / 24.995 | 0.137 |

Both placed and reset successfully. Mean and maximum place XY
error were 0.099 mm and 0.137 mm. No feedback interruption,
speed fallback, monitor trip, or staged-return replan occurred.
Case 8 had one rejected MoveIt pickup request before a passing
plan. Every setup and reset reply was confirmed and verified.
The final readback passed the saved-start check with 0.000926 rad
maximum arm error and 0.000195 rad maximum open-gripper error.
[Control results and timings](summary.csv) · [Final readback](final_readback.json)

At the same −1.56° cube yaw the controls passed, while the earlier
positive-corner repeats selected +1.5° relative yaw and failed.
Offset and selected grasp geometry changed together. This does
not isolate which caused the different outcome, and the passing
+0.5° corner preview does not establish measured lifting success.
