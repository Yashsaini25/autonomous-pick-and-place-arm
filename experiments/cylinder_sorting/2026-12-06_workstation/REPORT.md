# Workstation qualification record

The integrated workstation was built and staged in Gazebo and MoveIt.
The three-cylinder sequence passed private planning. Its first live
pickup stopped at the first-lift verification gate. The qualified
presentation rollback remains commit `bdcb02b` on `origin/main`.

## Visual evidence

| Scene | Overhead | Three-quarter |
| --- | --- | --- |
| Live Gazebo before the three-cylinder qualification | [Overhead](three-before-overhead.png) | [Perspective](three-before-perspective.png) |
| Live Gazebo at the protected stop | [Overhead](three-stopped-overhead.png) | [Perspective](three-stopped-perspective.png) |
| Five-cylinder layout in an isolated static Gazebo render | [Overhead](five-layout-overhead.png) | [Perspective](five-layout-perspective.png) |

The five-position preview renders the same fixtures, coordinates and robot
meshes. The display arm is posed away from the pickup points and trays to
show the slot outlines. The isolated world has no physics or controllers.
The run produced no completed sort, so the live stop pictures show the
actual final scene. See the [dimensions and reproduction commands](README.md).

## Geometry and private plans

The first 400 mm design attempt was blocked during restoration before
fixture creation. The proposed red tray extended toward the arm and its
provisional envelope returned only 25.00 mm of the required 40 mm
saved-start clearance. The revised red tray extends outward. Its full
96 × 58 mm envelope and both other trays passed the original gate on a
430 × 400 mm board. The revised scene passed the live and saved-start
MoveIt collision checks. Gazebo and MoveIt agreed on the fixture and
cylinder identities and poses. An offline audit independently matched
the generated Gazebo collision parts to the MoveIt tray boxes and
confirmed that the markings add no colliders.

All three private plans included the other cylinders in the collision
scene, with earlier drops moved only in that private copy. Each plan
checked pickup, carry, opening, a vertical 40 mm retreat and a timed
return. A static geometry audit of the five positions found 31.18 mm
minimum pickup centre spacing, 7.85 mm minimum cylinder-footprint margin
to the pickup-platform edge, and 38.00 mm slot spacing. The slot
clearance gate also considers an upright prior cylinder and a 7 mm
fall-drift allowance. The three private plans do not establish
second-slot reachability or physical containment.

| Planned pickup | Planned slot | Candidates | Private planning wall time (s) | Live outcome |
| --- | --- | ---: | ---: | --- |
| Green 17B-14 | GREEN-1 | 2 | 33.85 | Stopped at first-lift verification. No placement. |
| Red 17B-16 | RED-1 | 1 | 27.36 | Unattempted. |
| Blue 17B-13 | BLUE-1 | 2 | 45.76 | Unattempted. |
| Red from Batch 19 trial 9 | RED-2 | — | — | Five-cylinder motion was not admitted. |
| Blue from Batch 19 trial 17 | BLUE-2 | — | — | Five-cylinder motion was not admitted. |

GREEN-2 is a candidate slot. The five-cylinder planner is configured to
try GREEN-2 first so it can be independently exercised after the
three-cylinder qualification. RED-2, GREEN-2 and BLUE-2 currently have
geometric clearance evidence only. The five-object sequence has no
dynamic planning or placement result.

## Protected stop

The initial execution attempt returned to saved start, then stopped
while planning the first pickup when its ROS context became invalid.
It issued no pickup command. Independent readback then found all
three cylinders at their initial poses, with matching Gazebo and
MoveIt poses, an open gripper, no attachments and a 0.000379 rad
saved-start error. Re-admission in the same world and guard session
used a single ROS context and preserved the original identities and
stop record.

The re-admitted attempt completed pre-close, pregrasp, descent, closure
and the commanded 5 mm arm lift. The arm lift tracked within 0.002220 rad,
and measured peak arm tracking over this attempt was 0.011053 rad.
Closure reported a modelled 19.888 mm gap. The mandatory immediate
cylinder readback reported Z 49.9994 mm both before and after the arm
lift. The runner measured zero rise against the 4 mm minimum and stopped
without a carry, opening, retreat or return command.

A later independent readback found the green cylinder at
(37.953, 135.418, 54.999) mm in Gazebo. The MoveIt world still held
its last synchronized pickup pose. The difference was 5.0008 mm and
0.029356 rad. Red, blue and all fixtures still matched. The later
readback establishes that the two observations disagreed at different
times. It does not establish whether the cylinder moved late or the
immediate pose feed lagged. Next motion requires review and fresh
authorization. The next qualification should timestamp the continuous
and independent Gazebo cylinder samples against the controller result
and confirm their agreement at the first-lift gate.

The re-admitted sequence stopped after **156.33 s wall time**. Zero
sorting cycles completed. Available system memory stayed above 2323 MiB
during that attempt, and peak runner RSS was 261.20 MiB. The frozen
tracking limit and all other controller and guard settings remained in
force. No watchdog latch was present at readback. The watchdog created
an exit latch when the managed session was shut down. That historical
latch is preserved. [Planning, stop, tracking and readback records](evidence.tar.gz)
