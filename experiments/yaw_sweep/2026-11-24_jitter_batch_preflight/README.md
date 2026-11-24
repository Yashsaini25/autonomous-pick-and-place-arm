# Jitter batch preflight and open-gripper speed pilot

The [fixed jitter schedule](jitter_schedule.csv) was written before the
pilot. It covers each sign combination near the XY corners, uses all
ten yaw deciles, and spans commanded yaw from
−3.48° to −1.56°. The schedule was set before any outcome was measured.

The saved runner requires a cube position within a 0.300 mm
three-dimensional radius of its fixed saved center. The horizontal
offset alone exceeds that radius for 8 of the 10 prescribed cycles.
Cycle 1 would be 1.379 mm from the saved center before considering
vertical error. Cycles 5 and 10 are the only ones whose horizontal
offsets can pass the existing gate.
The actual saved-runner check produced the same result on local copies
of the live scene. It reported `Cube is not at the validated stand
position` for the eight out-of-range poses. [Read-only results](saved_runner_gate.json)

The batch stopped in preflight. No cube pose request was sent and no
pick or place was attempted. There are no pick or pick-and-place
success rates or Wilson intervals with zero attempts. Placement error,
the physical pass/fail boundary, and carry or return replanning rates
for the jitter cases are all unmeasured.

The separately approved open-gripper pilot completed at 2× requested
scaling, with 0.4 velocity and 0.8 acceleration scaling. Every sent
trajectory passed sampled speed, acceleration, and collision checks.
Transit used half the raw archived duration, the same timing as the
last saved pick's existing double-speed transit. The OMPL output
needed 4.04% more time to meet the interpolated speed and acceleration
bounds. The first checked OMPL path passed and no new plan was needed.

| Phase | Simulated duration (s) | Peak tracking error (rad) |
| --- | ---: | ---: |
| Saved pre-grasp transit | 14.387 | 0.009277 |
| 40 mm vertical retreat | 5.500 | 0.014900 |
| OMPL return | 5.978 | 0.017795 |

The OMPL tracking peak exceeded the 0.015 rad pilot threshold and
stayed below the 0.02 rad motion stop. The resulting selection is
1.5× (0.30 velocity and 0.60 acceleration scaling), which was not used
for a motion in this batch. The pilot elapsed 94.34 s wall time
including validation, planning, and readback. The arm finished within
0.001073 rad of the saved start, the gripper was open, and the
read-only start check passed. The cube and supports retained their
Gazebo poses. [Pilot metrics and final readback](speed_pilot.json)
