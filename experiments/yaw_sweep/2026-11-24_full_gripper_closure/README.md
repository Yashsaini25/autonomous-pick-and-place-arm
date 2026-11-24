# Full no-contact gripper closure at the saved arm pose

Both trials used the saved 4 s close to its full target (`open_fraction =
0.266`), followed by the saved 4 s reopen. MoveIt found no contacts at the
saved closure target or at the mechanical closed pose. The physical world
objects kept their Gazebo poses throughout both trials. The arm received
no command and stayed at the saved initial pose within its tolerance.

- Run 1 [controller state](run1_joint_trace.csv), [Gazebo link poses](run1_pad_poses.csv), and [derived jaw geometry](run1_jaw_geometry.csv).
- Run 2 [controller state](run2_joint_trace.csv), [Gazebo link poses](run2_pad_poses.csv), and [derived jaw geometry](run2_jaw_geometry.csv).
- [Jaw gap and midpoint plot](jaw_gap_and_midpoint.svg) compares both runs on their elapsed simulation clocks.

The joint traces keep the controller's simulation timestamp, the latest
bridged `/clock` timestamp, and wall-clock receipt timestamps. They record
command, feedback, error, output, and velocity for the six joints. The
Gazebo pose stream uses its own simulation timestamps on the same clock.
Approximate rate was 100 Hz for joint state. Median closure pad sample
interval was 14 ms in run 1 and 16 ms in run 2. Run 2 contains two equal
controller timestamps. Both samples at each timestamp are retained.

Pad geometry uses the active URDF finger collision boxes transformed by
the Gazebo link poses. The measurements are the inner support planes of
those boxes projected on the initial gripper jaw axis. Positive midpoint
shift is toward `finger_1`. Relative times are measured from the close
request. The 90% times refer to 90% of each finger’s measured, settled
inward travel in that run.

| Run | Open gap (mm) | Settled closed gap (mm) | Midpoint shift (mm) | `finger_1` 90% time (s) | `finger_2` 90% time (s) |
| --- | ---: | ---: | ---: | ---: | ---: |
| 1 | 55.381 | 19.784 | +1.759 | 3.264 | 3.232 |
| 2 | 55.381 | 19.784 | +1.759 | 3.275 | 3.242 |

All six joints reached and stayed within 0.002 rad of the closure target
by 3.898 s in run 1 and 3.902 s in run 2. The largest closure errors were
0.035828 rad at 2.029 s and 0.035337 rad at 2.114 s. Both runs completed
without meeting an abort condition.
