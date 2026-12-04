# Batch 18E — guarded Gazebo sorting performance

Batch 18B sample 14 provides the reference at 361.53 s elapsed, with 108.56 s of pickup and release planning, 24.96 s of measured carry planning, 9.71 s of reset, and 102.09 s of grasp hold after the closure action. Hold overlaps planning and motion. Archived action and pose feedback spans 196.513 s of simulation between the first and last moving-stage feedback. The archive lacks synchronized world statistics covering the entire cycle. The reference per-stage feedback and wall spans are in `reference_timing.json`.

The runner records commanded duration, collision validation, action execution wall and simulation time, feedback velocity, endpoint settling, blocking scene service totals, model and scene setup, planning, pose waits and reset. The world clock comparison uses the first and last observed world statistics and reports its sampling span separately from total execution wall time. Movement-stage simulation time is derived from independently timestamped Gazebo pose feedback. The independently monitored projected joint wrench is a reaction measurement.

## Velocity tests

The startup profiles `velocity-1`, `velocity-1.5` and `velocity-2` use arm velocity ceilings of 1.0, 1.5 and 2.0 rad/s in the generated robot descriptions and MoveIt configuration. They require the guarded provisional actuator model. Initial acceleration remains 1.0 rad/s² nominal and 0.60 rad/s² for the free-space tests. Profile `reference` uses the qualified 0.5 rad/s model. Free-space limits use a 0.30 velocity scaling factor. The profiles are selectable experiments, with live status recorded below.

The 1.0 rad/s runtime profile passed model verification in Gazebo and MoveIt. Its first test invocation stopped before motion because the private collision-model loader did not yet recognize the new generated URDF. After correcting that path, the unloaded, collision-checked 0.40 rad joint-1 outbound goal used 2.5025 s commanded duration, 0.29970 rad/s peak commanded velocity and 0.36893 rad/s² peak commanded acceleration. At sim time 185.550 s, the independent guard recorded joint 1 tracking error of −0.020078 rad and actual velocity −0.22308 rad/s under a −0.25182 rad/s command. The guard verified Gazebo paused at sim time 185.665 s. The return was withheld and the managed simulator was shut down. The 1.5 and 2.0 rad/s profiles were withheld after this result. No saturation was inferred from this fault sample. The fresh reference session was separately authorized against stopped session `20261204T012205Z-94953`.

## Planning and timed lifts

The experimental planning mode lazily generates candidates and tests orientations close to the preferred one first. It preserves the full candidate sweep and the original cap and collision checks. Within one unchanged candidate scene the identical pre-close collision sweep is reused. Closure and attached-lift scenes are constructed after descent validation. After lift, the runner checks the prepared carry from fresh measured joints and measured object attachment, including the interpolation, height, clearance, release geometry and gripper opening. A mismatch triggers measured carry planning. The controller's trajectory remains subject to the existing execution checks.

The lift presets request 8/18 s (reference), 4/9 s (half), or 2/4.5 s (quarter). Retiming uses polynomial extrema and preserves contact-phase bounds of 0.07 rad/s and 0.25 rad/s². The archived first lift permits 2 s. The archived additional lift requires at least 6.707 s under these bounds. Retiming retains the collision sampling density of the reference path.

## 4 s and 9 s lift trial

Both shortened lifts passed in the fresh reference session. They produced 4.993 mm of first lift and 24.977 mm of total lift at peak tracking errors of 0.00246 and 0.00472 rad. The prepared route passed its fresh-state checks before a missing success field raised a software exception prior to carry submission. The initial record was preserved. After verifying fresh stationary arm state, maintained grasp, held cylinder pose, fixtures, controller state and guard readiness, the same cylinder was carried and settled in the green bin. The resumed cycle recorded 0.094 mm release error, 0.000384 rad saved-start error and verified scene reset. Measured carry revalidation took 16.57 s in the resumed portion. The interruption inflated grasp hold to 196.43 s, so this is a partial comparison and does not establish an uninterrupted cycle duration.

## Timing definitions

Execution timing separates the validation wall interval, commanded interpolated duration, controller action wall interval, pose-stream simulation progress and settling. Cycle wall timing starts before pickup planning and ends after verified reset. The cycle clock uses fresh Gazebo world statistics, with the first and last sample limits recorded separately. Scene-service totals include waits and replies. They overlap planning and reset totals and must not be added again. Guard logs report projected joint reaction wrench and suspected saturation decisions. Neither signal measures motor torque.

## First uninterrupted qualification

The reference-velocity run with the quarter lift request and 0.75 descent factor completed in 252.24 s from cycle entry to verified reset. Gazebo advanced 233.059 s, averaging a real-time factor of 0.924 on the matching clock sample interval. Pickup and release planning took 77.85 s across two candidates, splitting into 47.73 s of pickup planning and 30.12 s of pre-grasp release preview. The held-state carry revalidation used the prepared route in 12.63 s. Grasp hold was 65.47 s and reset was 0.64 s. The stage action wall times sum to 83.83 s. Separate validation adds wall time outside the action intervals.

The cylinder rose 4.980 mm on the first lift and 24.966 mm total. The applied descent, first lift and additional lift lasted 13.5, 2.0 and 6.706 s respectively. Stabilization took 0.740 s at a 19.888 mm jaw gap. Peak arm tracking error was 0.01268 rad. The cylinder settled inside the green bin with 0.088 mm pre-release XY error. Saved-start error was 0.000377 rad and reset passed.

In the same run, the instrumented pickup-arm, carry-waypoint and release-endpoint IK calls took 1.04 s in total. Both MoveGroup requests took 1.23 s wall time. Thirty-nine planning-scene reads took 1.18 s and six independent cylinder-pose reads took 0.066 s. Collision processing and validation were the substantial remaining planning cost at this input. The standalone collision comparison replays the same archived configurations with and without the extra distance result.

## Collision validation comparison

The standalone replay compared 1,801 configurations per archived path with both distance policies. Decisions matched on every configuration. All samples of the archived rejected path collided, and all samples of the accepted path passed. The two checks took 9.28 versus 2.32 s on the rejected path and 10.82 versus 3.10 s on the accepted path. This tests the two archived green-pickup scenes only. The third live run uses the boolean collision result during execution validation, with the same sampling, collision matrix, geometry and on-failure contact reporting. Pickup and prepared-carry planning keep distance diagnostics.

The first attempt to use the boolean execution checker stopped before the pre-close command because the diagnostic wrapper rejected its constructor option. Its original record contains zero action feedback samples. The wrapper now forwards the option, and the regression test checks the installed diagnostic wrapper. The retry reused the independently verified, still-seated cylinder and wrote a separate record.

## Reproduction and rollback

Start the guarded realistic provisional actuator model with the reference performance profile. Any existing fault latch still requires the established explicit authorization and exact stopped-session IDs. The experiment runner expects a fresh record directory and a verified stationary scene. From the sourced workspace:

```bash
batch=experiments/cylinder_sorting/2026-12-04_batch18e
python3 "$batch/analyze.py" /tmp/batch18e-reference.json
python3 "$batch/compare_collision_checks.py" /tmp/batch18e-collision-replay.json
python3 "$batch/test_performance.py"
```

The motion runs use `qualify.py prepare <directory>` at a verified boundary and `qualify.py sort <directory> --lifts quarter`. The qualification command verifies the seeded green cylinder, runtime profile, saved start, fixtures, guard, feedback and controller state. The live quarter runs used `SORTING_DESCENT_SCALE=.75`. The execution-only distance comparison used `SORTING_EXECUTION_DISTANCES=0`. Leave the execution distance diagnostics enabled by using `SORTING_EXECUTION_DISTANCES=1`. The original runner settings use the reference velocity profile, `SORTING_LIFT_TIMING=reference`, `SORTING_DESCENT_SCALE=1`, `SORTING_FREE_SCALE=1`, `SORTING_CARRY_SCALE=1`, `SORTING_RETURN_SCALE=1`, `SORTING_FREE_ACCELERATION=.6` and `SORTING_PREPARED_CARRY=0`.

## Final qualification

The final run sorted sample 14 into the green bin, returned to saved start and reconciled the scene. It took **221.90 s including qualification preflight**, a **38.6% reduction** from the 361.53 s Batch 18B record. The cycle itself took 218.88 s and advanced 199.528 s of Gazebo time at a real-time factor of 0.912. The 180 s objective remains open. The fastest validated arm velocity ceiling is 0.5 rad/s, with 0.15 rad/s and 0.60 rad/s² free-space execution limits.

| Quantity | Batch 18B | Batch 18E quarter | Batch 18E quarter with execution distance diagnostics off |
| --- | ---: | ---: | ---: |
| Qualification wall time including preflight (s) | 361.53 | Unavailable | 221.90 |
| Cycle wall time after preflight (s) | Unavailable | 252.24 | 218.88 |
| World statistics simulation time (s) | Unavailable | 233.059 | 199.528 |
| Pickup and release planning (s) | 108.56 | 77.85 | 82.67 |
| Measured carry planning or revalidation (s) | 24.96 | 12.63 | 13.76 |
| Execution validation wall time (s) | Unavailable | 66.49 | 22.86 |
| Controller action wall time (s) | Unavailable | 83.83 | 86.00 |
| Grasp hold (s) | 102.09 | 65.47 | 55.17 |
| Grasp stabilization (s) | 0.916 | 0.740 | 0.718 |
| Jaw gap after stabilization (mm) | 19.888 | 19.888 | 19.888 |
| First and total lift (mm) | 4.996 / 24.980 | 4.980 / 24.966 | 4.984 / 24.963 |
| Pre-release XY error (mm) | 0.019 | 0.088 | 0.089 |
| Peak arm tracking error (rad) | 0.01270 | 0.01268 | 0.01266 |
| Scene reset (s) | 9.71 | 0.64 | 5.06 |

Final saved-start error was 0.000284 rad. Peak projected joint reaction magnitudes were 0.034, 0.203, 0.116, 0.026, 0.168 N·m for joints 1–5 respectively. There was one near-limit reaction reading and no suspected saturation or guard fault. Available memory stayed above 2505 MiB and runner RSS peaked at 222.7 MiB. The timings and guard observations describe this Gazebo scene and sample.

| Stage | Command (s) | Action wall (s) | Action sim (s) | Validation wall (s) |
| --- | ---: | ---: | ---: | ---: |
| 0.025 rad pre-close | 4.00 | 4.16 | 4.00 | 1.01 |
| free-space pregrasp | 7.50 | 7.91 | 7.53 | 1.47 |
| 40 mm pickup descent | 13.50 | 14.11 | 13.55 | 4.58 |
| closure | 4.00 | 4.21 | 4.05 | 0.99 |
| initial 5 mm lift | 2.00 | 2.11 | 2.03 | 1.74 |
| extra 20 mm lift | 6.71 | 10.03 | 6.74 | 4.18 |
| free-space carry | 16.94 | 17.91 | 17.01 | 3.29 |
| open for drop | 4.00 | 4.21 | 4.05 | 1.01 |
| 40 mm staged retreat | 11.00 | 11.96 | 11.03 | 3.27 |
| OMPL return | 9.04 | 9.41 | 9.08 | 1.33 |

Two uninterrupted cycles passed and the interrupted 4/9 s lift trial finished after verified held-state recovery. Pickup and release preview remains the largest planning cost. The full collision sweep, prepared carry revalidation, and final retreat and reset checks account for additional wall time. The optional 0.4 rad/s² acceleration setting and additional free-space scale options were implemented for separate comparison. The completed qualifications used the reference acceleration and free-space timing.

`results.json` contains the phase accounting, archived limit replay, memory summary and reaction measurements. `evidence.tar.gz` contains synchronized qualification traces, candidate trajectories and scenes, guard events, the preserved failed pre-motion attempts and the 1.0 rad/s fault. Process command lines were omitted from memory records.
