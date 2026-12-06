# Corrected lift timing qualification and carry stop

The corrected lift measurement at commit `2853e1a` passed in live
Gazebo execution. The three-object sequence stopped later at the
existing carry attachment gate. The accepted workstation geometry,
robot profile and previous qualified demonstrations were preserved.

| Cylinder / slot | Private plan wall time | First / total verified lift | Peak arm tracking | Live result |
| --- | ---: | ---: | ---: | --- |
| Green 17B-14 / GREEN-1 | 23.95 s | 4.996 / 24.983 mm | 0.010831 rad | Carry cancelled by the 4 mm attachment guard. |
| Red 17B-16 / RED-1 | 24.33 s | — | — | Pickup unattempted. |
| Blue 17B-13 / BLUE-1 | 29.10 s | — | — | Pickup unattempted. |

Managed session `20261206T072252Z-9959` verified the controller
profile, guard, Gazebo and MoveIt scene, stationary clock agreement
and all three private plans before motion. It retained the same three
cylinder identities. From sorting admission to the protected stop,
140.51 s wall time elapsed. No cylinder was placed and all release
slots remained empty. The arm did not execute release, withdrawal or
return. Five-object planning and execution were gated on a completed
three-object qualification.

## Live first-lift validation

| Event | Simulation time (s) | Local monotonic time (s) |
| --- | ---: | ---: |
| Last action feedback | 262.787 | — |
| Latest controller-state feedback at completion | 262.846 | 3837.777471 |
| Successful action result observed | — | 3837.778578 |
| Snapshot request dispatched | — | 3837.778922 |
| Independent state reader sent request | — | 3837.778993 |
| Gazebo full-state snapshot and reply | 262.853 | 3837.893582 |
| First matched dynamic pose received | 262.854 | 3837.794402 |

The request was dispatched 0.345 ms after local observation of the
action result and the independent reply arrived 115.0 ms after that
observation. The snapshot was 66 ms ahead of the last action feedback
and 7 ms ahead of the latest controller state. The dynamic and state
samples matched in pose and identity at adjacent physics steps. The
snapshot was accepted after the unchanged arm endpoint checks. The
first lift's peak arm tracking was below the 0.02 rad limit.

The independent cylinder centre heights before, during and after
the first lift were 50.0030, 51.3159 and 55.0033 mm. The live gate
computed rise from its immediate pre-command measurement and accepted
4.996 mm. For the extra lift, the snapshot was 58 ms ahead of the last
action feedback and the verified total cylinder rise was 24.983 mm.
Both live lift records contain the continuous dynamic samples, the
independent state snapshots, and the controller and receipt timestamps.

## Exact carry rejection

The existing carry gate cancelled the trajectory after reporting
**4.110104 mm of attachment deviation** against the 4 mm limit.
Cancellation was acknowledged and the runner confirmed stationary
arm feedback. Carry tracking peaked at 0.004516 rad. The late
independent readback found the green cylinder at
(40.959, 132.347, 74.976) mm in Gazebo after the arm stopped. The
MoveIt world still contained its synchronized pickup pose, as expected
for a stop before release and scene synchronization. The other cylinders
and the fixtures still matched. No commands were sent after cancellation.

The carry guard uses the latest arm state and the latest published
`/world/empty/pose/info` sample, with a receipt-age check. It does
not time-align those two samples. This run logged cylinder sample
timestamps 826–1767 ms behind the action feedback during carry.
The last emitted pair used pose time 290.210 s and controller time
291.037 s. Offline forward kinematics using that unaligned pair
gave 3.603 mm deviation. The same recorded cylinder sample compared
with arm joints interpolated to 290.210 s gave 0.0066 mm. Five
overlapping, interpolable samples gave 0.0058–0.0073 mm residuals.
The stopped Gazebo centre was 0.020 mm from the centre projected
using independent stationary joint readback. These comparisons
support timestamp skew as the cause of the observed carry rejection.
They do not identify where the delay accumulated or recover observation
coverage for the intervals without overlapping samples.

The recorded 4.110104 mm stop stands. A future attempt needs a
time-aligned carry monitor with the same 4 mm limit and a guarded
qualification in a fresh session. The corrected lift scheduling was
validated by this run. The integrated workstation still lacks a
completed sorting qualification.

Available system memory during execution stayed above 2259 MiB.
Peak runner RSS was 231 MiB. The managed Gazebo session was shut down
after capturing the stop. No additional motion attempt was made.
Both previous failure archives and the historic latches are retained.

## Actual Gazebo views and data

| Live scene | Overhead | Perspective |
| --- | --- | --- |
| Before sorting | [Overhead](early-before-overhead.png) | [Perspective](early-before-perspective.png) |
| Protected carry stop | [Overhead](early-stopped-overhead.png) | [Perspective](early-stopped-perspective.png) |

- [Timestamped lift, carry and scene evidence](early-dispatch-evidence.tar.gz)
- [Earlier lift investigation and protected stop](LIFT_DIAGNOSTIC.md)
- [Workstation dimensions and reproduction](README.md)
