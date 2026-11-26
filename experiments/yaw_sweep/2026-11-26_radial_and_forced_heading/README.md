# Aligned radial previews and forced-heading trials

## Joint limit and radial coordinates

Joint 2 is bounded in both URDFs between −0.3491 and +0.7854 rad
(about −20.002° and +45.000°). The 41.96° value is local to the
pickup IK. The measured planner reserves 0.04° for interpolation
below its 42° approach bound. The experiment preview also applies
41.96° when generating candidates. The MoveIt joint-limit YAML
specifies 0.5 rad/s velocity and 1.0 rad/s² acceleration for joint 2.

The base-to-saved-center radius is 157.629296 mm at 63.448185°.
The radial axis points outward along that ray and the across axis
is rotated 90° counterclockwise. The historic-case table records
the projected offsets and the exact change in radius separately.
Only the +1.310 mm outward, −0.430 mm across corner lost aligned IK
in the recorded cases. Its −2.20° yaw passed aligned IK at the same
offset, so radius alone does not predict the outcome.
[Historical case offsets and IK](historical_aligned_ik.csv)

## Model previews

The read-only sweep tested each requested radius from 150 to
165 mm at 0.5 mm spacing for both yaws. The 25 mm pick support
stayed at the saved center in all private scenes. The table lists
the best accepted IK seed, or the smallest residual when no seed
passed. Pad and edge metrics are from the full plan when available
and from nominal candidate geometry otherwise. No live pose changed.
[All 62 points and rejection reasons](radial_sweep.csv)

| Cube yaw | Aligned IK sampled pass span (mm) | Full-preview sampled pass span (mm) | Full-pass margin inward / outward from saved center (mm) |
| --- | ---: | ---: | ---: |
| −2.50° | 150.0–160.5 | 155.5–159.5 | 2.129 / 1.871 |
| −1.56° | 150.0–158.5 | 155.5–158.0 | 2.129 / 0.371 |

The spans refer to the tested 0.5 mm grid. At −2.50°, the 157.5 mm
first transit failed collision checking with the pre-close and a
fresh plan passed at 0.183 mm minimum clearance. The −2.50° cases at
160.0 and 160.5 mm passed aligned IK but overhung the fixed support.
At 161.0 mm, the solver reached 41.96° with 0.154 mm error and
failed the 0.150 mm IK criterion. At −1.56°, 158.5 mm reached
41.96° with 0.138 mm error and passed IK, but failed balanced closure.
The 159.0 mm residual was 0.219 mm at the same joint 2 cap.
[Transit recheck](radial_transit_recheck.jsonl)

## System load

The four-vCPU VM was at about 11.53/12.08/13.01 load average with
10–17 runnable tasks in the short sample. It had about 2.6 GiB
available RAM and 1.1 GiB of 4 GiB swap in use, with no observed
swap activity in the three one-second samples. The Gazebo GUI was
running and used about 210% CPU on a per-core basis. The Gazebo
server, GNOME Shell, MoveIt and Ptyxis followed at about 61%, 33%,
16% and 15%. GNOME Shell, Ptyxis and the Gazebo GUI were the largest
resident-memory consumers at about 370, 352 and 336 MiB. RViz was
absent. These process CPU figures are lifetime averages from `ps`.

Options discussed for a future run are closing the optional Gazebo
GUI while retaining the server, using a headless launch if a restart
is separately approved, and keeping builds or analysis out of motion
windows. Reducing desktop redraw or allocating more VM CPU are
additional options. No load changes were made. [Load snapshot](system_load.json)

## Motion schedule and feedback recording

The [fixed schedule](schedule.csv) contains two +0.5° requested
relative-yaw runs and one +1.0° run at the original positive corner.
The temporary wrapper verifies the schedule hash. It changes only the
candidate heading selection and records received action feedback
with monotonic time and simulation time. The controller feedback
header is used when valid, and the most recent Gazebo pose timestamp
is used for headerless feedback. The 1 s feedback watchdog is unchanged.

## Motion outcomes

| Trial | Requested / achieved relative yaw (°) | Max pad angle (°) | Min edge (mm) | First / total rise (mm) | Placement XY error (mm) | Outcome |
| --- | --- | ---: | ---: | --- | ---: | --- |
| 1 | +0.5 / +0.540264 | 1.569266 | 5.646237 | 4.9998 / 24.9907 | 0.033 | Placed and reset |
| 2 | +0.5 / +0.540276 | 1.569280 | 5.645935 | 4.9996 / 24.9904 | 0.027 | Placed and reset |
| 3 | +1.0 / +1.000000 | 2.017706 | 2.563576 | 0.1782 / — | — | Failed first lift, recovery and reset passed |

The two +0.5° requests reproduced a successful lift at the original
failing cube pose. The +1.0° trial left the cube seated 0.250 mm from
its setup, within the approved recovery window. All three monitor
switches, feedback checks, and saved-start checks passed. No speed
fallback or return replan occurred. The maximum accelerated tracking
error was 0.013455 rad. All pose requests were confirmed by Gazebo
and independently verified.

The wrapper logged 7,704 callbacks with both timestamps. It used
controller headers for 7,696 samples and the latest Gazebo pose
stamp for the eight headerless MoveIt callbacks. The longest
same-goal arm feedback gap was 0.713 s, below the unchanged 1 s limit.
[Feedback log audit](feedback_log_summary.json)

The 1.6° pass benchmark is consistent with the two successes.
The failure at 2.018° shows that 2.5° is not a necessary threshold
for failure. Angle, edge distance and approach route change
together. Three trials cannot isolate their effects or establish
a universal cutoff or a pick-failure rate for other poses.

The final cube was at the nominal pose and both supports retained
their positions. The saved-start check passed, with 0.000905 rad
maximum arm error and 0.000267 rad maximum open-gripper error.
[Per-run data and timings](summary.csv) · [Final readback](final_readback.json)
