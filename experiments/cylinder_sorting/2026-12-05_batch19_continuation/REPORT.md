# Batch 19 final reliability report

## Design and intervention

The fixed manifest has 20 coordinates, radial bounds 0.140–0.155 m and
azimuth bounds 50–120°. Seed 20261208 fixed the order and seven red,
seven green and six blue assignments. Every attempted sample retained its
published coordinate and colour, and each attempt retained its terminal
record. Physical sorting means verified simulated settling in the
matching bin. Complete protocol includes validated return and scene reset.
Uninterrupted success additionally requires a complete protocol with no
in-cycle recovery or observed scene timeout or unconfirmed reply.

The original segment stopped after trial 9 and four automatic recoveries.
Trial 9 physically sorted and both return attempts failed pre-execution
timing replay. The original rejected paths and private return scene
were unavailable. In an isolated MoveIt reconstruction, four of eight
regenerated routes passed and four reached acceleration peaks around
1.77 rad/s². Those values belong to the regenerated routes. The
[diagnosis](DIAGNOSIS.md) documents the historical readback, the
reconstruction inputs and the exact reconstructed states.

One operator-authorized fresh Gazebo startup reinitialized the world at the
original sample 10 with a fresh identity. It verified controller readiness,
guard and interlock, runtime model and mass profile, fresh start, fixtures
and independent Gazebo/MoveIt pose and identity readback. The initial joints
were near zero and a collision-validated return established saved start.
The prior trial 9 outcome remains ABORTED. The operator intervention does
not reclassify the earlier result or start a new sample schedule.

The [original preflight](../2026-12-04_batch19/presentation/runtime_configuration.json)
recorded checkout `230a1bd9256f392d03bfdb652db1c6b9ca330b62`, the Batch
18E freeze. That Git revision identifies the checkout, while the original
trial runner and reset changes were captured later in `ffdd5e5`.
The [continuation preflight](presentation/continuation_runtime.json)
recorded `ffdd5e5` as its motion implementation baseline.
Both segments used the `realistic` mass model, `provisional` actuator
limits, `velocity-1` and `gain-0.2`. The ceiling was 1.0 rad/s, the
controller ran at 100 Hz with a 1 ms physics step, and free-space
commands were limited to 0.30 rad/s and 0.60 rad/s². The mandatory
tracking limit was 0.02 rad. Mass, gripper, effort and joint limits
were retained.

After Trial 1's unconfirmed spawn reply, the original campaign switched
reset mutations to fresh transport processes for Trials 2–9. Trials
10–20 carried forward that reset behavior. The restart introduced a
separate journal and two additional automatic recovery allowances.
It introduced no behavior-changing correction to planning, motion,
return validation, or the robot configuration. All six automatic
recoveries were used across the two segments, four before and two
after the operator restart. The operator reinitialization is recorded
separately.

## Results

All 20 scheduled samples were attempted once. There were 14 SUCCESS,
six ABORTED, zero FAILED and zero UNATTEMPTED. The four unknown physical
outcomes were planning aborts before pickup motion. The main denominator
includes all six aborts. The conditional result uses only trials with
determinate physical outcomes and describes sorting within that subset.
Overall reliability is reported across all attempts. The Wilson 95%
intervals are descriptive for this interrupted study with a single
fixed sample schedule.

| Measure | Observed | Wilson 95% interval |
| --- | ---: | ---: |
| Valid pickup-and-carry plan | 16/20 (80.0%) | 58.4–91.9% |
| Verified physical sorting, all attempts | 16/20 (80.0%) | 58.4–91.9% |
| Verified physical sorting, determinate outcomes | 16/16 (100.0%) | 80.6–100% |
| Complete protocol | 14/20 (70.0%) | 48.1–85.5% |
| Uninterrupted complete protocol | 14/20 (70.0%) | 48.1–85.5% |

| Segment | Attempts | Verified physical | Conditional physical | Complete and uninterrupted, each | Unknown physical |
| --- | ---: | ---: | ---: | ---: | ---: |
| Original, 1–9 | 9 | 7/9 (45.3–93.7%) | 7/7 (64.6–100%) | 5/9 (26.7–81.1%) | 2 |
| After operator restart, 10–20 | 11 | 9/11 (52.3–94.9%) | 9/9 (70.1–100%) | 9/11 (52.3–94.9%) | 2 |

Parentheses in the segment table show Wilson 95% intervals. All nine
continuation successes passed grasp, both lifts, carry, release,
settled containment, return and reset. Across the full campaign,
verified physical and complete counts respectively were red 4/7 and
4/7, green 6/7 and 5/7, and blue 6/6 and 5/6.

| Trial | Colour | Terminal phase | Physical outcome | Automatic recovery |
| --- | --- | --- | --- | --- |
| 1 | Blue | Unconfirmed next-object spawn acknowledgement during reset | Verified | 1, stopped-host restart verified next sample |
| 6 | Green | Bounded pickup-and-carry planning rejected all 5 candidates | Unknown | 2, next original sample verified |
| 7 | Red | Bounded pickup-and-carry planning rejected all 7 candidates | Unknown | 3, next original sample verified |
| 9 | Green | Post-drop return timing rejection before command submission | Verified | 4, regenerated return rejected before command submission |
| 11 | Red | Bounded pickup-and-carry planning rejected all 8 candidates | Unknown | 5, next original sample verified |
| 18 | Red | Bounded pickup-and-carry planning rejected all 8 candidates | Unknown | 6, next original sample verified |

The planning aborts include private-scene collision rejections. Trial 18
also recorded a timing rejection for an individual carry candidate.
All six aborts retained their original terminal status. The return
rejection from trial 9 did not recur after restart.

## Timing and measured limits

Completed-cycle times cover the protocol through verified reset. Partial
duration fields remain in the per-trial data when available and are
excluded from the timing summary. Units are seconds and SD is sample
standard deviation.

| Completed cycles | Clock | n | Mean | Median | Min | Max | SD |
| --- | --- | ---: | ---: | ---: | ---: | ---: | ---: |
| Original segment | Wall | 5 | 170.28 | 177.99 | 146.37 | 189.77 | 19.38 |
| Continuation segment | Wall | 9 | 138.87 | 135.90 | 124.62 | 169.54 | 16.20 |
| Full campaign | Wall | 14 | 150.09 | 143.14 | 124.62 | 189.77 | 22.83 |
| Full campaign | Simulation | 14 | 129.33 | 124.42 | 112.72 | 153.42 | 15.41 |

Twelve of the 14 completed wall-clock cycles took under 180 s. Timing
varies with sample and simulator throughput, so these chronological
segments do not isolate a speed effect.

Campaign wall time from original setup measurement to the last recorded
terminal result was 5,326.47 s. It consists of 1,698.76 s in the original
segment, 2,116.28 s between that segment's recorded stop and the next
startup, and 1,511.43 s for the continuation including reinitialization.
The operator reinitialization took 69.33 s from startup to verified
admission readiness. Automatic recovery downtime was at least 110.29 s
using recorded reservation and observation spans. Four short spans end
at their last observed recovery sample. Recovery 4 has a 4.38 s
reservation-to-last-worker-sample span and a 69.72 s span to the later
logged stop, which includes reporting delay. Detailed timestamp
definitions are in [the summary JSON](presentation/summary.json).

Peak recorded arm tracking error was 0.01247 rad against a 0.02 rad
limit. Peak measured arm speed was 0.31179 rad/s. Peak absolute
joint-axis projected reaction for joints 1–5 was 0.04938, 0.22774,
0.11615, 0.03514 and 0.16884 N·m respectively. These are measured
reaction-wrench projections. The independent configured actuator
effort ceilings were 1.0, 1.0, 1.0, 0.17 and 0.17 N·m. The largest
recorded release error was 9.89 mm. Minimum recorded available memory
during trials was 2,371.2 MiB and maximum recorded runner RSS was
224.6 MiB. The per-trial CSV records stage outcomes, timing, candidate
counts, memory, scene-reply exceptions and recovery. Empty telemetry
fields indicate unavailable or unreached measurements.

## Closeout and limitations

After the last reset, all three controllers were active, maximum
saved-start error was 0.000399 rad, gripper joints were open, the
attached-object list was empty, and independent fixture readback
agreed between Gazebo and MoveIt. Managed headless session
20261204T183733Z-112753 was then stopped. The final ledger has six
automatic recoveries used and no samples left.

The 49-coordinate workspace map is a separate planning snapshot
with source configurations and untested positions retained. Current
physical results are in the per-trial CSV. The experiment used
known cylinder positions and provisional mass and actuator parameters
in Gazebo. Loaded servo capability, physical gripper behavior and
mechanical limits still require hardware validation. The two run
segments share the frozen motion stack and differ in restart history
and the approved recovery cap. Both evaluation segments ran headless.
Presentation screenshots or video of a demonstration still need to
be captured.
