# First-lift pose timing and requalification

Commit `992006f` is the integrated workstation baseline. It is **not
live-qualified**. It preserves the workstation geometry and the protected
stop. The separate `bdcb02b` demonstration is the qualified rollback.
This investigation uses the same three pickup coordinates and the same
arm, controller, actuator, collision, grasp and guard settings.

## Reconstructed measurements

| Source | Qualified green pickup at bdcb02b | Integrated-workstation protected stop |
| --- | --- | --- |
| Pose topic during closure, sampled in action feedback | 99 records, 7 distinct positions, simulation stamps 340.299–344.252 s | 119 records, 1 distinct position, simulation stamps 1183.890–1187.492 s |
| Continuous cylinder observation just before the lift | XYZ (37.9514, 135.4412, 50.0069) mm | XYZ (38.0418, 135.4138, 49.9994) mm |
| Pose topic during 5 mm lift, sampled in action feedback | 43 records, 43 distinct positions, simulation stamps 347.349–349.265 s. Z changed from 50.0070 to 54.9956 mm. | 54 records, 1 distinct position, simulation stamps 1191.660–1194.480 s. Z stayed at 49.9994 mm. |
| Controller action end record after last logged feedback | 55.81 ms monotonic wall time | 13.30 ms monotonic wall time |
| Peak measured arm tracking error during lift | 0.002200 rad | 0.002220 rad |
| Grasp stabilization report | 19.8880 mm modeled closure gap and 0.0932 mm XY shift | 19.8880 mm modeled closure gap and zero reported XY shift |
| First independent post-lift read over the pose topic | 4.9954 mm rise | 0 mm rise |
| Later independent Gazebo observation | Unneeded for admission | XYZ (37.953, 135.418, 54.999) mm. The status command's log began about 39 s after the controller end. The individual pose stamp is unavailable. |

The table uses the raw controller and cycle traces in the qualified
[rollback archive](../2026-12-06_presentation_multi_object/evidence.tar.gz)
and the [integrated baseline archive](evidence.tar.gz).
The monitored cylinder between commands comes from the continuous Gazebo
`/world/empty/pose/info` subscription. The action-feedback `sim_stamp`
in those archives is the latest **cylinder-message** header stamp. It is
not a timestamp of the controller feedback. The action-end record marks
local handling of the controller result, followed by the endpoint joint
check. The historic independent before/after reads used a separate
transport node but subscribed to the same pose publisher. They returned
the first complete message, with no comparison to the controller epoch,
and retained only the pose. Receipt age on the continuous subscription
established traffic liveness without proving measurement age relative
to the arm.

Both runners inherited that implementation. The baseline diff added
station fixtures, placement hooks and a private-return check, with no
change to the lift or pose code. Both completed these particular lift
attempts in one active ROS context following their own pre-pickup
re-admissions. An earlier context error happened before motion in the
workstation's first execution process. The protected lift ran in its
replacement process with normal arm action feedback and a successful
controller result. A watchdog exit latch appeared only during managed
shutdown and remains in the baseline evidence.

The plateau extends through closure and the entire lift with advancing
object-message timestamps. That rules out an explanation based solely
on an identical replayed header or a routine one-frame result/pose
ordering difference. It suggests a frozen pose value or an object that
had yet to move. The original data cannot distinguish pose publication
or processing latency from object dynamics, establish agreement between
the ROS controller clock and Gazebo pose clock, or establish the exact
time of the later 5 mm pose change. MoveIt's held pickup position was a
planning scene snapshot, outside the physical-motion measurement.

## Measurement gate

For the workstation only, the runner records the controller action
feedback header, the controller-state header and local receipt
timestamp, and the monotonic time at which the successful action result
was observed. It captures the Gazebo dynamic cylinder topic before,
during and after each lift, with per-message simulation time, monotonic
receipt time, model entity ID, position and quaternion. Before and
after motion, an independent full-state service snapshot identifies
the same model and its physics iteration. The first lift also records
an independent snapshot while the trajectory is active, triggered
after 0.75 s of controller simulation time. The full-state request
takes a snapshot on an update step. The Gazebo dynamic and regular topics are
live publications of the simulation pose components.
[Gazebo SceneBroadcaster implementation](https://github.com/gazebosim/gz-sim/blob/gz-sim10/src/systems/scene_broadcaster/SceneBroadcaster.cc)

The gate takes a single full-state snapshot and the first matching
dynamic sample by time and identity, without searching for a greater
rise. It requires agreement within the existing scene-boundary pose
tolerance of 0.1 mm and 0.002 rad. The post-motion state must be at or
after the two controller feedback timestamps and within 0.10 s of
them in simulation time. The request and correlated response have a
0.50 s wall budget from observed controller completion. The 100 Hz
controller and nominal 60 Hz pose publication, together with roughly
50 ms action-feedback intervals in the rollback trace, inform these
transport limits. The budget allows acquiring time-correlated data.
It does not add a dwell for an object to reach the displacement target.
Exceeding either bound, reporting inconsistent poses or observing an
inadequate lift stops the sequence.

A pre-motion stationary gate checks transport and the Gazebo pose
component against the synchronized cylinder. The independent state reader
runs in a separate process because Gazebo requests in the subscribing
Python process timed out. A discovery request warms the reader while
stationary. A second stationary request exercises the same transport
deadline as the lift and checks the ROS controller clock against Gazebo.
Ordinary settling,
endpoint, closure and lift thresholds continue to apply. The first lift
requires 4–6 mm and total lift requires 23–27 mm. The underlying
single-object and qualified three-object entry points retain their
original lift observations. Offline checks include stale data, a wrong
entity and selection of an initial low measurement even when a later
measurement is high.

## Fresh guarded run and second stop

Managed session `20261206T070702Z-7555` used the unchanged 430 × 400 mm
workstation. Initial staging timed out querying the live scene before
MoveIt synchronization. Read-only reconciliation found all original
cylinders and fixtures at their specified poses and no attachments.
The workstation synchronized those same objects and verified their
primitives without respawning or moving them. The stationary transport
test initially timed out in the subscribing process. The separate
state reader recovered transport in the same scene. A warmed request
completed in 89.2 ms wall time. Its dynamic sample was 2 ms newer than
the full-state snapshot and the stationary controller stamp was 73 ms
newer. All three private plans then passed.

| Cylinder and slot | Private plan wall time | Live result |
| --- | ---: | --- |
| Green 17B-14 / GREEN-1 | 26.59 s | Physical lift observed. Timestamp gate stopped the sequence before carry. |
| Red 17B-16 / RED-1 | 26.20 s | Pickup unattempted. |
| Blue 17B-13 / BLUE-1 | 30.24 s | Pickup unattempted. |

### Fresh lift observations

| Measurement | Gazebo simulation time | Green cylinder centre Z |
| --- | ---: | ---: |
| Independent full-state snapshot before lift | 579.005 s | 50.0030 mm |
| Correlated dynamic sample before lift | 579.008 s | 50.0030 mm |
| Independent full-state snapshot during lift | 582.836 s | 51.2059 mm |
| Last action-feedback record, with continuous pose sample | 584.060 s controller, 584.055 s pose | 54.9981 mm |
| Independent full-state snapshot after controller result | 584.184 s | 55.0038 mm |
| First dynamic sample at or after that snapshot, recovered offline | 584.185 s | 55.0038 mm |

The independent before, during and after snapshots show that the
cylinder rose during the commanded lift. The total observed rise
was about 5.001 mm. The original zero-displacement symptom did not
recur. The fresh evidence supports physical lift on this attempt
and does not establish why the original run reported a frozen pose.

The action-result observation was at monotonic time 3222.561755 s.
The last action feedback was stamped 584.060 s and the separate
controller-state sample was stamped 584.111 s. The full-state request
was dispatched 62.923 ms after result observation, after the arm's
endpoint checks, and its snapshot was stamped 584.184 s. It was
124 ms newer than the last action feedback and 73 ms newer than
controller-state feedback. There is no evidence of a clock epoch
mismatch or arm tracking failure. The snapshot was too late relative
to the action-feedback fence. The live gate correctly withheld
admission on that attempt. The offline dynamic sample comparison
does not retroactively clear the gate.

Peak arm tracking was 0.010833 rad across the attempt and 0.002189 rad
during first lift. Sorting stopped after 113.78 s wall time with zero
completed placements and empty slot occupancy. Independent later
readback still saw the held cylinder at Z 54.997 mm in Gazebo. Its
planning-scene copy was 4.9985 mm away at the last synchronized pickup
pose. The red and blue cylinders and fixtures matched across both
scenes. No carry, slot release, retreat or return ran. The five-object
plan and motion were gated on a completed three-object qualification.

The local correction dispatches the state snapshot immediately on
successful action-result observation, overlapping the unchanged arm
endpoint verification. The gate applies the same 100 ms simulation and
500 ms wall limits and only admits the pose after endpoint verification.
Four regression checks passed. A read-only commissioning test used a
synthetic result observation with a 65 ms endpoint delay on the stopped
scene. Dispatch began 0.61 ms after the marker, and the matching
Gazebo state was 5 ms ahead of the controller stamp. This validates
scheduling and readback at rest. Live motion with the revised dispatch
requires a new authorized qualification.

### Evidence

- [Live starting overhead](timed-before-overhead.png) and [starting perspective](timed-before-perspective.png)
- [Live protected-stop overhead](timed-stopped-overhead.png) and [stopped perspective](timed-stopped-perspective.png)
- [Timestamped source data, guard and scene evidence](timed-qualification-evidence.tar.gz)

The static five-cylinder previews in the [baseline report](REPORT.md)
remain design views. Neither integrated revision has completed a live
sorting qualification.
