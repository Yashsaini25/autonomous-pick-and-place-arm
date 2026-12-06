# Three-cylinder presentation demonstration

The green, red and blue cylinders all settled in their matching bins in
one Gazebo world. The runner verified a collision-checked return to saved
start after each object. It continued from green to red to blue without
a scene reset, object recreation, teleport or manual intervention once
the first pickup started. Gazebo, MoveIt and the original three object
identities remained in use throughout. This is a presentation
demonstration under a known-coordinate protocol.

| Order and sample | Result | Cycle wall time (s) | Simulation time (s) | Peak arm tracking (rad) | Final centre XYZ (m) |
| --- | --- | ---: | ---: | ---: | --- |
| 1 · Green 14 | Contained and returned | 167.85 | 131.85 | 0.01232 | (0.137235, 0.036666, 0.036000) |
| 2 · Red 16 | Contained and returned | 174.34 | 139.58 | 0.01222 | (−0.142034, 0.055057, 0.036000) |
| 3 · Blue 13 | Contained and returned | 149.24 | 128.49 | 0.01229 | (−0.140107, 0.150566, 0.036000) |

Sorting and per-object boundary checks took **496.38 s** wall time.
From the first setup memory observation through the last durable result,
**686.45 s** elapsed. That interval includes initial scene staging,
private checks, the checked move to saved start and the pre-pickup
pause. Independent final readback verified all three cylinder identities
and bin containments, matching Gazebo and MoveIt poses, an open gripper,
zero attachments and a 0.000377 rad maximum saved-start error.
All measured tracking peaks stayed below 0.02 rad. During sorting,
minimum available system memory was 2504 MiB and peak runner RSS was
223 MiB. Guard session 20261206T051051Z-125443 used 1.0 rad/s configured
velocity, gain 0.2, the 100 Hz controller and 1 ms physics step.

## Scene and admission

The [workspace](workspace.svg) uses the existing pickup collider and bin
locations, with a separately selected 10 mm visual grid. Collision
geometry for the marked and original table is identical. Minimum
cylinder centre separation at setup was 31.18 mm (11.18 mm edge gap).
Minimum seated footprint margin to the pickup boundary was 1.23 mm for
red. Initial live and saved-start collision checks passed.

All three private pickup, lift, carry and opening plans passed before
motion. Candidate counts were 2, 1 and 2 in green, red, blue order.
The forecast placed earlier cylinders upright at their predicted release
XY and bin floor height in private scenes. The saved checked scenes
show all three unique cylinders and no passive-cylinder collision
permissions. Actual motion replanned and revalidated with fresh scenes
and measured settled poses. The private forecasts were never applied
to the live scene.

The initial launch stopped on the first object's pose monitor before
any pickup command. The existing trace subscribed during construction
and could cache the active pose before the multi-object runner added its
passive subscriptions to the monitored set. The runner now clears the
initial cache and waits for all passive and active poses under the
guard. It uses a separate Gazebo transport node for independent boundary
readback. The original stop and completed initial saved-start motion are
preserved. A deliberate re-admission verified the original identities,
fixture and cylinder poses, saved start, empty attachments, frozen
runtime and unchanged guard session. There was no scene restart or
mutation at that pause. All subsequent pickups completed in one
autonomous sequence. The final source also serializes demo invocations
using a shared runner lock.

The Gazebo [overview](gazebo-final-overview.png) and
[overhead view](gazebo-final-overhead.png) show the actual completed
scene with the marked pickup area. They were captured using a graphics
client after the guarded sorting run had finished. The managed
simulator was stopped after capture and the host process list was
checked.

## Five-cylinder feasibility

A geometry check reused the three verified pickup points plus two
single-object physical successes from the archived Batch 19 CSV. The
candidate additions are green Trial 13 at (0.09385384, 0.12068481,
0.050) m and blue Trial 17 at (−0.07215191, 0.13299501, 0.050) m.
The five-point pickup layout has 31.18 mm minimum centre spacing and
the same 1.23 mm minimum table-edge margin. The extra coordinates
have single-object evidence only. A five-object grasp and carry
search was not run.

The 60 mm inner bin width can geometrically fit two upright 20 mm
cylinders. Example centres at ±16 mm along a bin axis would leave
12 mm nominal cylinder-to-cylinder clearance and 4 mm nominal wall
clearance. The existing qualified release rule caps the payload
centre at 10 mm from the bin centre. Within that disk two ideal
release centres can be at most 20 mm apart, giving zero nominal
clearance for two upright cylinders. With the measured green and
blue settled positions, the largest achievable separations from
those occupied positions are only 12.05 mm and 19.24 mm respectively.
Drop drift and tilted projections require additional clearance.
The five-object evaluation therefore stopped at the bin-occupancy
check. It would need separately validated in-bin release targets,
including opening, fall, and retreat clearance around actual occupied
slots, before a five-object run could be admitted.
