# Batch 18E continuation — Gazebo speed and qualification

## Recovered configuration and state

The active project is `~/autonomous_pick_place_ws`. The separate `~/robot_ws`
checkout was at `def644d` on a different remote. The scoped Batch 18E commit
`fdf481a` was verified and pushed from the active repository to `origin/main`.
The unrelated Batch 16 boundary file was excluded. A host-level process and
ROS/Gazebo check found the prior reference simulator still running. The
headless instance was at saved start within 0.000279 rad, with an open gripper,
active controllers, no cylinder or attachment, and synchronized fixtures.
It was stopped before the first new experiment. The initial sandboxed probe
could not see host process state or access Gazebo transport.

Batch 18A supplies the 0.433178 kg provisional mass model. Batch 18B supplies
the 1.0/1.0/1.0/0.17/0.17 N·m limits and independent actuator guard and
watchdog. Batch 18C's single-servo models remain deferred. PLA is confirmed.
Infill, remaining physical masses, joint-limit calibration and loaded servo
performance are pending. The supplied MG996R and MG90S nominal unloaded speeds
of 6.98 and 13.09 rad/s at 6 V remain reference figures. The experiment uses
Gazebo only.

## Original 1.0 rad/s fault

| Measurement | Archived or reconstructed result |
| --- | --- |
| Axis, motion | Joint 1, unloaded −0.40 rad outbound from zero |
| Model and test ceilings | 1.0 rad/s model, 0.30 rad/s free-space test and 0.60 rad/s² acceleration limit |
| Planned profile | 2.5025 s, 0.299700 rad/s and 0.368932 rad/s² cubic-interpolation extrema |
| Fault instant | 185.550 s simulation time, 0.890 s into the reconstructed trajectory |
| Command and measured position | −0.097599 and −0.077522 rad |
| Command and measured velocity | −0.251820 and −0.223083 rad/s |
| Commanded acceleration at fault | −0.253511 rad/s², reconstructed from the archived reference position on the interpolation |
| Tracking | Controller's joint-1 error −0.020078 rad at the fault. Guard observation at 185.390 s showed −0.015383 rad. The preceding action sample maximum was 0.019798 rad. The threshold stops on the first observed exceedance, with no dwell. The time spent above the limit is unresolved. The physics advanced 0.115 s from trigger stamp to independently confirmed pause. |
| Projected reaction wrench J1–J5 | [+0.00000159, −0.181299, −0.111144, +0.004868, −0.001740] N·m |
| Controller and physics | 100 Hz manager and 1,000 Hz physics, from the recorded 10 ms and 1 ms startup periods. Plugin position gain 0.1. Action status monitor configured at 20 Hz. |
| Feedback timing | Fault controller and joint feedback both stamp 185.550 s. Their receiver arrival difference was 0.195 ms. Local sample age at latch was about 85 ms. Earlier periodic observations differed by 0–11 ms in simulation timestamp. The controller's own tracking error uses synchronized controller state. Absolute publisher-to-receiver latency was not measured. |
| Local real-time factor | 0.971 using matched simulation and receiver-monotonic endpoints between 184.600 and 185.550 s. The action reported 0.820 s from first to last feedback and 0.968 s total wall interval. These intervals have different endpoints. |

The leading explanation is position-loop lag while accelerating. At gain 0.1
and 100 Hz the documented position interface has an effective coefficient of
10 s⁻¹. Numerically, the trigger sample satisfies
`abs(v_measured) * (1 - 0.1) / (0.1 * 100) = 0.0200775 rad`, consistent with
an error sampled after one 10 ms update of that response. Tracking error rose
smoothly as reference velocity rose. The axis with the fault carried little
sampled projected wrench, the controller and joint sample stamps agreed, and
the same cubic replay reproduced the reference velocity to numerical
precision. This supports response lag over saturation, feedback mispairing or
an interpolation discontinuity. Acceleration exposed the lag. Projected
reaction wrench measures the joint reaction, and direct actuator saturation
telemetry was unavailable. Source and configuration references are the
[gz_ros2_control position-interface documentation](https://control.ros.org/lyrical/doc/gz_ros2_control/doc/index.html#notes-on-the-command-interface)
and [Batch 18E evidence](../2026-12-04_batch18e/REPORT.md).

## Experimental changes

`--controller-profile gain-0.2` changes Gazebo's position gain from 0.1 to 0.2
with the same 100 Hz controller manager and 1 ms physics step. This plugin
setting is shared across the position-controlled arm and gripper interfaces.
The gripper joints, geometry, command interfaces, targets and durations are
unchanged. `--controller-profile reference` preserves the original response.
Changing the controller update rate was deferred because the current
comparison isolates gain and a rate change would also change effective gain
and feedback scheduling.

The provisional model verifies arm effort, position and velocity axis values
against the live Gazebo model and MoveIt description before motion. The selected
arm model velocity is also applied in MoveIt joint limits. Free-space defaults
to 30% of the selected model ceiling, with acceleration capped at 0.60 rad/s².
Retiming checks interpolated extrema and uses collision sampling at least as
dense as the source path. Descent, both lifts, retreat and gripper phases keep
their contact-specific timings and checks.

`SORTING_PLANNING_DISTANCES=0` removes optional distance diagnostics from
the fast pickup preview and release/carry preview, including measured prepared
carry. The collision queries and their sampling, allowed contacts, explicit
table/rim/opening geometry checks and the fallback pickup distance-ranking
measurement remain. The original distance behavior is the default. This
setting was combined with `SORTING_EXECUTION_DISTANCES=0` to reduce wall time.
Any cycle timing comparison includes both planner and motion changes.

## First unloaded pass and interrupted qualification

At gain 0.2 the 0.75 rad/s model completed both 0.40 rad unloaded directions
with 401 collision replay samples per direction, 0.224775 rad/s peak reference,
0.207525 rad/s² peak reference acceleration, and 0.226511 rad/s maximum actual
velocity. Peak tracking error was 0.009168 rad. Measured endpoint dwell
completed in 0.557 and 0.561 s including the required 0.5 s stable window.
The simulator logged gain 0.2, and the live guard verified all five joint axes.

The first green trial under this setup was aborted during closure when the
agent server interrupted the runner. The runner entered hold because it did
not receive cancellation acknowledgement. The Gazebo controller logged that
it processed the cancel and then failed to deliver the response. Independent
readback showed an open gap around the seated cylinder, no attachment, and
matching Gazebo and MoveIt object poses. The last recorded gap was 23.098 mm,
before the 23 mm switch and before stabilization. Pregrasp tracking peaked at
0.008897 rad, descent at 0.001856 rad and closure at 0.015461 rad. No actuator
guard motion fault was recorded. The managed shutdown reported a transient
MoveIt-group timeout. An independent host check subsequently found no running
Gazebo or MoveIt before the user-authorized fresh retry. Preserve the aborted
record and the shutdown watchdog latch.

One subsequent startup attempt stopped before motion because the old MoveIt
process manifest remained registered after its process exited. The independent
guard required exactly one registered live session. The startup cleanup
removed the stale manifest and stopped its own candidate session. A protected
fresh startup then established verified guard readiness and prepared a new
green-cylinder identity.

The 0.75 rad/s retry completed pickup, 4.995/24.982 mm lifts, retained carry,
green-bin containment and the return to within 0.000361 rad of saved start.
Measured peak arm speed was 0.23210 rad/s and arm tracking was 0.00927 rad.
The run was **ABORTED at scene reset**. The removal request timed out at
5.02 s, and the runner's independent scene reads remained unavailable over its
bounded retry interval. A fresh external status process subsequently confirmed
the cylinder was gone in Gazebo and still present in MoveIt. The two simulator
hosts were stopped with that historical outcome and unresolved ledger preserved.

This is the same class of intermittent scene service failure observed in
Batch 16. The subsequent experiment enables
`SORTING_FRESH_RESET_READBACK=1`, which uses a bounded fresh transport process
for each reset model-list query. It queries the same full Gazebo scene service,
requires the arm and ground in its reply, preserves independent MoveIt
readback, and treats a timeout or malformed reply as unavailable. Its selection
is recorded per cycle. The exact-identity removal request remains single-shot.

## Matched 1.0 rad/s unloaded retry

The fresh gain-0.2 session repeated the original 0.40 rad outbound path with
the same 2.5025 s duration, 0.299700 rad/s reference peak, 0.368932 rad/s²
acceleration peak and 401 replay samples. Outbound tracking peaked at
0.011942 rad and actual speed at 0.302447 rad/s. Return tracking peaked at
0.012104 rad and actual speed at 0.303174 rad/s. Both actions succeeded,
settled within the existing 0.002 rad tolerance and held the required 0.5 s
stationary window. The original test at gain 0.1 exceeded 0.02 rad before peak
speed. The matched comparison strengthens the position-response explanation.

## First complete faster qualification

The gain-0.2, 1.0 rad/s model completed green sample 14 in **149.97 s through
verified reset**, or 162.97 s with qualification preflight. This is a 31.5%
reduction from the 218.88 s reference cycle. It advanced 130.246 s of
simulation at a matching-interval real-time factor of 0.869. Pickup and
release planning took 38.86 s and measured carry revalidation 5.28 s. The
controller action intervals totalled 70.78 s. Gazebo acknowledged the cylinder
remove in 1.61 ms, and three fresh scene reads and MoveIt removal/readback
completed the reset in 1.30 s.

The run recorded 0.30495 rad/s actual peak arm speed and 0.012269 rad peak arm
action tracking error. Grasp stabilized in 0.761 s at a 19.888 mm gap. The
cylinder rose 4.995/24.982 mm, with a peak measured attachment disagreement of
0.517 mm during carry, settled in the green bin and had 0.095 mm pre-release
XY error. The returned arm was within 0.000348 rad of saved start. The sampled
joint peak projected reaction magnitudes were 0.0343/0.2034/0.1112/0.0281/
0.1682 N·m. The guard recorded one near-limit reaction observation and no
suspected saturation or tracking fault. Minimum available memory was
2479 MiB, with 220.2 MiB peak runner RSS.

| Green sample 14 | Batch 18E reference | Gain 0.2, 1.0 rad/s |
| --- | ---: | ---: |
| Commanded pregrasp (s) | 7.50 | 4.34 |
| Commanded loaded carry (s) | 16.94 | 7.90 |
| Commanded free-space return (s) | 9.04 | 4.97 |
| All commanded stages (s) | 78.68 | 62.41 |
| All action wall intervals (s) | 86.00 | 70.78 |
| Pickup and release planning (s) | 82.67 | 38.86 |
| Measured carry revalidation (s) | 13.76 | 5.28 |
| Execution validation wall (s) | 22.86 | 26.46 |
| Grasp hold (s) | 55.17 | 36.92 |
| Reset (s) | 5.06 | 1.30 |
| Complete cycle wall (s) | 218.88 | 149.97 |

The hold interval overlaps action, planning and validation. The reference and
continuation use different planner diagnostic settings and were measured in
separate simulator sessions. Present the matched unloaded replay as the
gain comparison and the full-cycle table as the combined workflow comparison.

## Three-colour 1.0 rad/s qualification

| Historic sample | Colour | Cycle wall (s) | Including preflight (s) | RTF | Peak arm speed (rad/s) | Peak arm tracking (rad) |
| --- | --- | ---: | ---: | ---: | ---: | ---: |
| 14 | Green | 149.97 | 162.97 | 0.869 | 0.30495 | 0.012269 |
| 16 | Red | 146.03 | 148.51 | 0.896 | 0.30765 | 0.012306 |
| 13 | Blue | 163.62 | 166.40 | 0.816 | 0.30569 | 0.012364 |

All three runs passed guarded grasp, both lifts, retained carry, settled
containment, saved-start return and verified reset. Red pickup/release planning
took 34.22 s and blue took 44.71 s. Fresh readback reset took 1.30–1.62 s across
the three cycles. These were previously validated positions in the order green,
red, blue. The randomized evaluation remains separate.

## 1.5 rad/s progression

The longer unloaded 0.65 rad joint-1 probe reached 0.44955 rad/s peak
commanded and 0.45464 rad/s peak measured at unchanged 0.60 rad/s² limit.
The interpolated acceleration peak was 0.51083 rad/s². Both directions passed
401 collision checks with peak tracking errors of 0.01799 and 0.01830 rad
and about 0.56 s of endpoint settling including the 0.5 s stable window.

The 1.5 rad/s green cycle passed in 173.83 s (186.70 s including preflight),
with 0.45708 rad/s peak actual arm speed and 0.018404 rad peak arm tracking.
Stable gap was 19.888 mm. Measured lifts were 4.996/24.983 mm, and the
maximum measured attachment disagreement was 0.758 mm. The arm returned
within 0.000357 rad, and reset took 2.03 s. Its total commanded motion dropped
from 62.41 to 57.17 s compared with the 1.0 rad/s green run. Its measured
cycle real-time factor was 0.767 versus 0.869, and pickup/release and carry
planning took 51.30 versus 44.15 s combined. The faster joint movement
therefore did not translate into faster measured cycle wall time for green.

The unloaded measurements at gain 0.2 were consistent with about 0.040 s of
effective tracking lag. Extrapolation to the 2.0 and 3.0 rad/s profiles'
free-space targets of 0.60 and 0.90 rad/s gives roughly 0.024 and 0.036 rad
tracking error. Those targets exceed the 0.02 rad budget under the measured
response. The 2.0 and 3.0 rad/s settings and higher stages were withheld.
Controller rate and free-space acceleration remained fixed throughout.

Red sample 16 also passed at 1.5 rad/s in 178.82 s through reset (183.56 s
including preflight), with 0.46789 rad/s measured arm speed and 0.018732 rad
peak tracking. The cycle RTF was 0.758. The blue preparation stopped
before its sort or any arm motion when the Gazebo scene service stopped
responding after spawn. Its unfinished ledger is preserved. The faster
model is validated for unloaded J1 and two defined loaded paths. It remains
outside the selected three-colour configuration.

## Frozen configuration for Batch 19

Select the **1.0 rad/s model ceiling with position gain 0.2**, 100 Hz
controller update and 1 ms Gazebo physics timestep. The free-space command
cap is 0.30 rad/s and acceleration limit is 0.60 rad/s². The three fixed
qualification runs had a median wall cycle of 149.97 s, all met 180 s
including preflight, and peak arm tracking retained at least 0.00763 rad of
margin to the 0.02 rad limit. Both green and red at 1.5 rad/s took longer
end to end despite shorter commanded motions. The 1.0 setting offers the
measured throughput and tracking margin to carry into the randomized test.

Use the realistic mass profile (0.433178 kg), provisional effort ceilings
(1.0/1.0/1.0/0.17/0.17 N·m), existing joint position limits and original
six-command gripper. The wrapper requests quarter lifts, applies the 0.75
descent scale (13.5 s), and revalidates the prepared carry against the
measured attachment and live scene. The 2.0 s and approximately 6.707 s
green lifts obey 0.07 rad/s and 0.25 rad/s² contact-motion limits.
Use fresh independent scene probes for reset and omit only the optional
distance diagnostics during fast planning and execution collision checks.

```bash
# Append an explicit --prior-stopped-guard ID for each authorized stopped session.
scripts/start_sim.sh --no-scene --robot-model realistic --actuator-profile provisional \
  --controller-profile gain-0.2 --performance-profile velocity-1
```

To reproduce the fixed green qualification in a fresh evidence directory, use
the sourced ROS and workspace environment.

```bash
export OPENBLAS_NUM_THREADS=1
export SORTING_DESCENT_SCALE=.75 SORTING_FREE_ACCELERATION=.60
export SORTING_FREE_SCALE=1 SORTING_CARRY_SCALE=1 SORTING_RETURN_SCALE=1
export SORTING_PLANNING_DISTANCES=0 SORTING_EXECUTION_DISTANCES=0
export SORTING_FRESH_RESET_READBACK=1
batch=experiments/cylinder_sorting/2026-12-04_batch18e
python3 "$batch/qualify.py" prepare /tmp/green-qualification --sample 14
python3 "$batch/qualify.py" sort /tmp/green-qualification --lifts quarter --profile velocity-1
```

The 218.88 s reference remains available with reference controller and
velocity, quarter lifts, 0.75 descent, prepared carry enabled, execution
distance diagnostics off, planning distance diagnostics on, and the
original reset readback. Keep the original startup and runner defaults as
the general rollback. See the [original Batch 18E report](../2026-12-04_batch18e/REPORT.md)
for its archived qualification.

Batch 19 has a frozen coordinate manifest and zero attempts. Review the
[proposed evaluation](BATCH19.md) before starting it.

The frozen trials retained the cylinder with peak measured attachment
disagreement of 0.449–0.517 mm. The maximum observed joint-1 to joint-5
reaction magnitudes across the three runs were 0.0407/0.2210/0.1112/0.0311/
0.1688 N·m. One joint-5 near-limit reaction observation was logged per
cycle, with no suspected saturation decision or actuator guard fault.
At least 2479 MiB of memory remained available in the sampled frozen runs.
The higher-speed red trial reached 0.784 mm peak attachment disagreement
and stayed below 0.02 rad tracking. The highest measured arm speed in this
batch was 0.468 rad/s on that path.

Final host readback found only the blue cylinder in Gazebo after the
1.5 rad/s preparation failure, with the arm at saved start and an open
gripper. The managed simulator was stopped. The old identity and the
shutdown watchdog latch were preserved. Batch 19 preparation should
continue to require confirmed cross-scene synchronization before motion.
The evidence archive contains raw traces, guard records, candidate paths,
and selected startup and shutdown records. Memory process command lines
were omitted.
