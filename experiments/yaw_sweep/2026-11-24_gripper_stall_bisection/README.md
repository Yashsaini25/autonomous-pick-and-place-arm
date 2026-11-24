# Gripper stall bisection

Each test used the saved gripper position profile and the running Gazebo
controllers. Interior poses are fractions of accumulated Euclidean joint
distance along the saved pre-grasp trajectory. The 75% prefix was retimed
after the initial interpolation failed the velocity and acceleration
check. That rejected candidate sent no motion and is retained in the
summary as a preflight record.

A stall means an absolute tracking error above 0.1 rad while the same
joint is within 0.002 rad of its measured position at that closure's
start. An acknowledged stall cancellation ended the closure and the
approved reopen was checked separately. Paths were checked against the
live scene before sending arm or gripper goals.

- [Batch results and path checks](batch_summary.jsonl) include the tested fractions, outcomes, controller tracking peaks, and sampled clearances.
- The `*_joint_trace.csv` files record six-joint command and feedback on the controller's simulation clock. The corresponding `*_pad_poses.csv` files record time-stamped Gazebo finger-link poses. Arm-leg samples were omitted from these trace files.
- The [jaw comparison](jaw_comparison.svg) and [projected pad geometry](jaw_geometry.csv) align the two streams with their native simulation timestamps. Time zero is the first controller sample whose reference changes by at least 0.00001 rad from the phase baseline. The raw phase offset uses the last bridged clock available to the recorder before the command and can include pre-goal delay. The plot ends stalled runs at the last available pad sample at or before the stall trigger.

At the nominal open aperture all six targets are zero to numerical
precision. Joint 1, joint 3, and the right guide are at their upper
limits. This VM links DART 6.16.6. The position interface sends a
proportional velocity command. DART's servo clips that command to
velocity and position-derived bounds and bounds the solver impulse by
the joint force limits. The direct force actuator has its own command
clamp. At an upper limit the position-derived bound blocks outward
velocity. An inward velocity command is eligible to move back inside
the limit. [gz_ros2_control position path](https://github.com/ros-controls/gz_ros2_control/blob/lyrical/gz_ros2_control/src/gz_system.cpp#L758-L807) · [Gazebo DART actuator selection](https://github.com/gazebosim/gz-physics/blob/gz-physics9/dartsim/src/JointFeatures.cc#L146-L209) · [DART 6.16.6 joint constraint](https://github.com/dartsim/dart/blob/v6.16.6/dart/constraint/JointConstraint.cpp#L309-L400) · [DART force command clamp](https://github.com/dartsim/dart/blob/v6.16.6/dart/dynamics/detail/GenericJoint.hpp#L290-L322)

| Test order | Transit arc fraction | Result | Minimum closure finger–cube separation (mm) |
| --- | ---: | --- | ---: |
| 1 | 50.00% | Completed closure | 98.349 |
| 2 | 75.00% | Completed closure after retiming the arm prefix | 23.954 |
| 3 | 87.50% | Right guide stalled at 1.071 s, with −0.102180 rad error | 15.368 |
| 4 | 81.25% | Right guide stalled at 1.069 s, with −0.101702 rad error | 14.447 |

The observed bracket was between 75% and 81.25%. At the 87.5% stall,
joint 1 had moved to −0.083646 rad and the right guide remained near
zero. Both stalled trials reopened and reset. The 87.5% reopen was
revalidated after feedback settled following cancellation. Its first
validation sent no command.

At the saved start, the off-limit test closed the gripper by 0.025 rad
before repeating the 87.5% transit. Joint 1 and the right guide arrived
at −0.025000 and −0.024785 rad. Both followed the remaining closure.
The right guide's peak error fell to 0.034341 rad, and the maximum final
joint error was 0.00000711 rad. Minimum modeled finger-to-cube clearance
was 14.539 mm in transit and 15.368 mm in closure. The jaw gap reached
19.82 mm, with a 1.69 mm midpoint shift toward `finger_1`. In the
open-start run at the same pose, the last sample before the stall
showed 53.35 mm gap and 0.21 mm midpoint shift. This result implicates
the starting aperture at this posture. The trace does not expose DART
servo impulses or joint-limit constraint forces.

At pre-grasp, joint 1 and the right guide again remained at numerical
zero and exceeded the stall threshold in the same controller sample,
1.020 s after the first measurable command change. Their errors were
−0.102536 and −0.101702 rad. Minimum modeled closure clearance was
23.247 mm. The last pad sample before the trigger measured a 53.82 mm
gap and a 0.43 mm midpoint shift toward `finger_1`. The gripper
reopened after cancellation with a maximum error of 0.00000396 rad.

The final staged return used the existing arm controller. Each exact
trajectory was revalidated with the gripper open immediately before
sending. Both controller goals succeeded.

| Segment | Waypoints | State checks | Duration (s) | Max joint step (rad) | Peak tracking error (rad) | Minimum finger–cube separation (mm) |
| --- | ---: | ---: | ---: | ---: | ---: | ---: |
| 40 mm vertical retreat | 221 | 1,109 | 11.000 | 0.004091 | 0.007476 | 23.237 |
| OMPL return | 114 | 732 | 11.254 | 0.010000 | 0.009292 | 27.958 |

The final arm joints were `[0.099344549, 0.060712851, -0.060311698,
0.000338168, 0.000821146]` rad. The maximum error against the saved
start was 0.000931 rad. The gripper was open within 0.000157 rad, and
the saved runner's read-only start check returned `PASS`. Gazebo
reported 0.000 mm translation and unchanged orientation for the cube
and both supports. The bisection and diagnostics recorded no object
displacement. The lowest logged available memory was 2,314.7 MiB.

| Gazebo entity | Settled XYZ (m) | Yaw |
| --- | --- | ---: |
| `pick_cube_01` | (0.070461393, 0.141004210, 0.049999421) | −2.5° |
| `pick_cube_support_01` | (0.070461393, 0.141004210, 0.020000000) | 0° |
| `place_cube_support_01` | (0.135000000, 0.070000000, 0.020000000) | 0° |
