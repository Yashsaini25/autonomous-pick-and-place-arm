# Carry-feedback timing investigation

The carry-stop record at `a846108` and the live-validated lift
implementation at `2853e1a` are preserved. The accepted workstation
geometry, Gain 0.2 controller, actuator ceilings, collision checks
and 0.02 rad tracking limit are used for this investigation. The lift
continues to use the 100 ms action-related timestamp gate and accepts
a first rise of 4–6 mm.

## Where the delay appeared

In the qualified narrow-platform run at `bdcb02b`, the green carry
contained 212 action-feedback records and 211 distinct cylinder poses.
Its pose stamps advanced by 7.855 s over 10.575 s of wall time. That
runner did not log the action-message simulation stamp, so the old
trace cannot establish the same source-skew measurement.
Both runners used the ordinary Gazebo pose subscription and
same-receipt-order attachment comparison in `one_cycle.py`.

In the integrated run archived at `a846108`, the last part of the
extra lift already showed up to 1.282 s of pose-source lag. During
the failed carry, 28 action records contained only 11 distinct
cylinder positions. The old pose stamps advanced 2.131 s over
1.374 s of wall time while the action stamps advanced 1.191 s.
That catch-up behaviour, preceded by already-old pose stamps,
establishes a delivery backlog relative to the controller time.
It is inconsistent with a fixed clock epoch offset or a single
delayed controller result. The five timestamp-overlap comparisons
and the independent stopped reading support timestamp skew as the
cause of the indicated deviation, while leaving the unobserved
intervals open. [Protected-stop measurements and replay](CARRY_STOP.md)

The arm-state, gripper and joint-state subscriptions run in a dedicated
ROS executor with sensor-data QoS. The action executor handles
controller ACKs, feedback and cancellation. The Gazebo pose callback
runs independently of those executors but shares the Python interpreter
with planning replay, message conversion, forward kinematics and
logging. The old callback updated its receipt timestamp for every
message even when its simulation timestamp was old. Its receipt-age
check could therefore pass while comparing poses from different times.
The legacy feedback callback also scanned every pose in each message.
The planned carry underwent about six seconds of validation before
dispatch. While the carry was active there were regular short ROS
spins, guard and memory checks, FK and trace writes, with no synchronous
full-state request in that loop. The historical evidence does not
measure the scheduler or transport residence time of an individual
message well enough to identify the exact trigger for the backlog.

The SceneBroadcaster publishes both pose streams at a nominal 60 Hz.
The full stream includes static models, links and visuals. The dynamic
stream includes non-static models and their links. Gazebo Transport's
receive queue is process-wide, with a default high-water mark of 1000
messages in the installed API family. Neither receipt time nor queue
capacity is a measurement of simulation freshness. [Gazebo Sim SceneBroadcaster](https://github.com/gazebosim/gz-sim/blob/gz-sim10/src/systems/scene_broadcaster/SceneBroadcaster.cc) · [Gazebo Transport queue reference](https://gazebosim.org/api/transport/15/classgz_1_1transport_1_1NodeShared.html)

Generating the two workstation descriptions produced 43 fixture and
cylinder visuals in the qualified narrow scene and 456 in the integrated
scene, excluding the unchanged robot and ground. In the integrated
stationary probe, the full stream carried 505 poses and about
30,389 bytes per message. The dynamic stream carried 19 poses and
about 1,496 bytes. Both arrived at about 58 Hz during normal reception.
The larger static scene therefore increases full-stream conversion and
callback work. A controlled 350 ms scheduling stall in the stationary
probe process reproduced catch-up in both subscriptions in that
process, with peak interpolated backlog ages of roughly 339 and
346 ms. Because the small in-process stream also backed up during the
deliberate stall, scene size alone does not explain the failure. The
isolated process supplied its own receipt timestamps, making delay in
the parent observable independently of pose-message stamps.

## Correction and validation

The integrated workstation's carry guard now pulls poses for the active
cylinder from an isolated dynamic-feed process. Its Gazebo queue is
bounded at 64 messages. Two stationary probes with an eight-message
queue rejected a lapse longer than 100 ms. In the recorded lapse,
the in-process subscribers continued to receive poses while the
isolated subscriber fell behind. A five-second check on each side of
a deliberate stall with the 64-message queue verified 580 fresh
comparisons and rejected the stall. Increasing queue capacity did
not change the acceptance age, timestamp or attachment limits.
The 580 comparisons had median and maximum producer-to-parent delays
of 1.63 and 25.77 ms. Producer-to-check delay was 19.26 ms median and
77.65 ms maximum. The largest arm interpolation bracket was 15 ms.
The largest measured latest-arm versus pose stamp difference was 93 ms.

The carry monitor uses the dedicated controller-state executor to
keep a bounded arm history. For each admitted cylinder pose it
interpolates only between joint samples bracketing the same simulation
timestamp, with a maximum 75 ms bracket. It does not extrapolate.
The arm feed, isolated producer, parent receipt, latest successful
comparison and separate latest-only ROS simulation clock have freshness
checks. The carry window is 100 ms. A missing bracket can wait only
while the last validated comparison is fresh. A lost sample, stale
queue or expired comparison fails the guard. The predicted cylinder
centre uses the existing measured attachment and exact URDF FK.
An actual attachment error above 4 mm still stops the trajectory.
The ordinary fixture, gripper, arm, interlock and memory checks remain
active. The qualified historical runners retain their original monitor.

Eight automated checks cover synchronized input, delayed poses,
missing feedback, joint gaps, a pending future pose, a dropped sample,
joint and object streams that are both stale, and a physical 5 mm
displacement. The archived 28 carry pairs are replayed and all are
rejected for excess source skew before a physical-slip diagnosis can
be made. The read-only test deliberately stalls the probe process
around one normal monitoring window and records the gate's exact
rejection. The separate qualification addresses live behaviour.

## Fresh guarded qualification outcome

The tested run used managed session `20261206T101231Z-14035`.
All three objects were present from initial staging and remained in
the same scene. Scene synchronization, the stationary lift timestamp
check, the carry transport test, and all three complete private plans
passed. The authorized live sequence stopped during its first carry.

| Cylinder and slot | Private plan wall time | Verified first / total lift | Peak arm tracking | Live outcome |
| --- | ---: | ---: | ---: | --- |
| Green 17B-14 / GREEN-1 | 22.89 s | 4.995 / 24.983 mm | 0.010892 rad | Carry cancelled over the freshness limit before release. |
| Red 17B-16 / RED-1 | 22.57 s | — | — | Unattempted. |
| Blue 17B-13 / BLUE-1 | 25.80 s | — | — | Unattempted. |

The first-lift snapshot contained the green cylinder at Z 55.0024 mm
and was 52 ms ahead of the last action feedback. The extra lift was
57 ms ahead of the last action feedback. Both passed the existing
timestamp and displacement limits.

The carry monitor accepted 147 matched comparisons, including
admission and moving samples. Peak synchronized error was
**0.04362 mm** and the final matched error was 0.00811 mm. The largest
joint bracket was 20 ms. Producer-to-parent delay was 4.67 ms median
and 29.71 ms maximum. The total producer-to-check delay was 27.30 ms
median and 87.46 ms maximum. The legacy Gazebo full-stream sample at
those same checks was 352–1817 ms behind the independent simulation
clock. This directly demonstrates that the prior lag could coexist
with current cylinder data in a separate receiver. It further
separates source-specific delivery or processing delay from delayed
physical movement or an advancing-clock inconsistency. The original
stall's exact queue and scheduler trigger remains unresolved.

The final matched cylinder sample was at 428.988 s, bracketed by
428.987 and 428.997 s. Its local check time was 14191.483767 s.
The subsequent trip was **“Unpaired carry cylinder feedback is older
than 100 ms”**. The predicate rejects a pending pose whose callback
age, parent receipt age or lag behind the newest arm simulation stamp
exceeds 100 ms. The trip did not retain the rejected sample and those
three ages, so the exact member that expired cannot be identified
from the record. This was a freshness rejection and did not indicate
more than 4 mm of measured attachment deviation.
The local stop record now includes the exact rejected source stamps
and each of the three ages. A ninth regression test exercises the
diagnostic and confirms that a newer sample cannot clear a stale
unprocessed sample. This logging change was verified offline after
the live stop.

Carry cancellation was acknowledged and the runner confirmed
stationary feedback. Carry tracking peaked at 0.009968 rad.
Independent stopped Gazebo readback found the held cylinder at
(52.716, 120.357, 74.975) mm. Using the final matched attachment and
the independently read stopped joints gave 0.0238 mm residual.
The other two cylinders and fixtures still agreed across Gazebo and
MoveIt. The active MoveIt world copy retained the pickup pose at the
protected stop, before release synchronization.

The sequence ended after **144.55 s wall time**, with zero placements
and empty slot occupancy. It never reached release, final containment
or return. Available system memory remained above 2250 MiB during
execution and peak runner RSS was 232.68 MiB. The session was stopped
after readback and photographs. The condition for five-object planning
was never met. No further motion attempt was made. A new guarded trial
requires approval. The next unresolved issue is the isolated path's
100 ms observation gap under actual motion.

| Live Gazebo scene | Overhead | Perspective |
| --- | --- | --- |
| Before sorting | [Overhead](aligned-before-overhead.png) | [Perspective](aligned-before-perspective.png) |
| Protected stop | [Overhead](aligned-stopped-overhead.png) | [Perspective](aligned-stopped-perspective.png) |

[Archived transport probes, lift records, matched carry data and stopped scene](aligned-carry-evidence.tar.gz)

For read-only commissioning in a synchronized stationary scene, use
the same sourced shell as the [workstation workflow](README.md).
This script records both transport streams and a bounded scheduler
stall without issuing any motion command.

```bash
python3 "$station/probe_carry_timing.py" "$three/layout.json" \
  "$three/carry-transport-probe.json" --seconds 5
python3 "$station/test_carry_feedback.py"
```
