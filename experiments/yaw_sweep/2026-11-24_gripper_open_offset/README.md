# No-contact gripper open-offset diagnostic

The test used the saved pre-grasp transit and the saved four-second
gripper closure profile, starting each closure from measured, settled
joint positions. The trial offset commanded −0.01 rad for joints 1 and
3 and the right guide. The other three targets were zero. The
contingency used the coordinated 0.025 rad pre-close from the earlier
bisection, applied at the saved start and held during transit.

The sampled collision checks used the shared MoveIt scene and the
independent Gazebo cube pose. The stop threshold was 5 mm of modeled
finger–cube clearance. The recorded path-clearance values are
separating-axis lower bounds on box distance. A closure stall used the
approved rule of absolute tracking error above 0.1 rad while the joint
remained within 0.002 rad of its measured start.

- [Batch records](batch_summary.jsonl) give the settled positions, goal
  outcomes and clearance checks.
- The joint and Gazebo pad streams share the native simulation
  timestamps. [Closure metrics](closure_metrics.json) summarize
  signed peaks and projected jaw geometry. The plot and derived CSV
  start at the first controller sample with a reference change of at
  least 0.00001 rad. At a stall, the final geometry is from the last pad
  sample at or before the trigger. Peak joint errors can include samples
  captured while cancellation settled.
- The wrapper and analysis ran from temporary files. The runner,
  robot model, controller configuration and tolerances stayed unchanged.

The first pre-grasp trial settled with joints 1 and 3 and the right
guide still at numerical zero after the −0.01 rad command. Joint 1
triggered the closure stall at −0.100619 rad tracking error. The
remaining identical pre-grasp trials were skipped. The first reverse
reset goal was rejected before movement because its last waypoint had
nonzero terminal velocity. The wrapper zeroed the endpoint velocity and
acceleration and revalidated the trajectory before sending the reset.

The fallback reached pre-grasp with joints 1 and 3 and the right guide
at −0.025000, −0.024494 and −0.024785 rad. The closure completed, with
0.0000078 rad maximum final error, and the gripper reopened. The
pre-grasp result compares an unsuccessful small offset command issued
at the test pose with a coordinated larger offset established at the
saved start. Offset magnitude, which joints were displaced, and the
pose at which that displacement was established all changed.

A replay of the stalled pre-grasp trace puts the proposed 0.06 rad
threshold crossing at 0.869 s from the first detectable controller
reference change, with a 54.420 mm measured gap. The actual 0.1 rad
stall criterion tripped at 1.061 s. This replay did not send a goal or
test cancellation at 0.06 rad.

At 81.25%, joints 1 and 3 reached −0.01 rad while the right guide
remained at zero. The right guide stalled at −0.102180 rad tracking
error and the gripper reopened. The modeled closure clearance was
14.216 mm. The proposed 0.06 rad threshold would have tripped at
0.881 s, when the gap was 53.641 mm. The actual stall tripped at
1.071 s.

| Closure | Peak absolute errors, J1 / J2 / J3 / J4 / left guide / right guide (rad) | Final sampled gap (mm) | Final midpoint shift toward `finger_1` (mm) |
| --- | --- | ---: | ---: |
| Pre-grasp, −0.01 rad command | 0.100619 / 0.019272 / 0.025876 / 0.019234 / 0.019253 / 0.099801 | 53.862 | 0.420 |
| Pre-grasp, coordinated 0.025 rad pre-close | 0.034635 / 0.034635 / 0.033889 / 0.034572 / 0.034607 / 0.034354 | 19.784 | 1.692 |
| 81.25%, −0.01 rad command | 0.019189 / 0.019421 / 0.018772 / 0.019384 / 0.019402 / 0.102180 | 52.808 | 0.176 |

[Pad trajectories](closure_pad_comparison.svg) · [Projected pad geometry CSV](closure_pad_geometry.csv)

The open-gripper return started at the 81.25% pose. The 40 mm vertical
retreat and OMPL return passed revalidation on their exact interpolated
trajectories before execution. Minimum finger–cube clearance was
14.448 mm and 40.891 mm. Peak arm tracking error was 0.005534 and
0.009322 rad. The arm finished within 0.000896 rad of the saved start
and the gripper was open within 0.000106 rad. The read-only runner
start check returned `PASS`. Gazebo found no pose change for the cube
or the supports. [Return metrics and Gazebo readback](return_summary.json)
