# Handoff

Batch 18E is closed. The qualified Gazebo profile uses a configured
1.0 rad/s arm ceiling, position gain 0.2, a 100 Hz controller and 1 ms
physics. Free-space commands use 0.30 rad/s and 0.60 rad/s². The
0.02 rad tracking limit, provisional 0.433 kg model, actuator ceilings
and gripper are retained. The 218.88-second profile and other rollback
profiles remain available.

Batch 19 is complete. All 20 original samples were attempted once.
There were 16 verified simulated physical sorts, 14 complete and
uninterrupted protocols, six aborts and four unknown physical outcomes.
Trials 1–9 retain their historical results. Trial 9 sorted, then
failed return timing validation before motion. The original paths and
private return scene were unavailable, so the diagnosis used a labelled
private reconstruction. The original preflight recorded 230a1bd and the
continuation used ffdd5e5. Both used the same frozen motion settings.

One operator-authorized restart preceded sample 10. Automatic recoveries
5 and 6 were used after planning aborts on samples 11 and 18. All six
authorized automatic recoveries have now been used, and no samples
remain to run. Session 20261204T183733Z-112753 was stopped after verified
return and empty attachment state. Preserve historical guard latches.

Use the [current Batch 19 report](experiments/cylinder_sorting/2026-12-05_batch19_continuation/REPORT.md)
and [review index](experiments/cylinder_sorting/2026-12-05_batch19_continuation/README.md)
for the presentation. The approved continuation commit 3919112 is on
origin/main. The upload ZIP is `batch19_review.zip` at the workspace
root. Demonstration visuals still need to be captured. Keep Gazebo
stopped until a demonstration is requested. Vision, speed optimization,
hardware calibration and single-servo gripper work remain deferred.

The separate presentation demo sorted green 14, red 16 and blue 13 in
one Gazebo world in 496.38 s. A pre-pickup monitoring stop was preserved,
then the unchanged scene and guard passed re-admission. No scene reset
or intervention occurred after sorting began. The five-object geometry
check found inadequate separation within the frozen release envelope.
See the [demo instructions and evidence](experiments/cylinder_sorting/2026-12-06_presentation_multi_object/README.md).
Gazebo was stopped after the final screenshots. The single-object demo,
rollback profiles and Batch 19 remain available.

Workstation baseline 992006f, lift fix 2853e1a and prior carry
evidence a846108 are on origin/main. Preserve the accepted geometry,
all earlier archives, bdcb02b and Batch 19.

The aligned carry monitor passed offline replay and 580 stationary
comparisons. It retains the 4 mm limit, 100 ms carry freshness and lift
timestamp checks, and 0.02 rad arm tracking limit. During the one
authorized run in 20261206T101231Z-14035, the green cylinder passed both
lifts and 147 synchronized carry comparisons. Peak attachment error
was 0.04362 mm. The active legacy stream lagged by up to 1817 ms.
The isolated path detected an unpaired observation older than 100 ms
and cancelled. No placement occurred. The five-object gates remain
closed. Gazebo is stopped. Preserve the latches and evidence.
See the [carry timing record](experiments/cylinder_sorting/2026-12-06_workstation/CARRY_ALIGNMENT.md).

The approved 3856fee is on origin/main. Two read-only guarded benches
passed three private plans. The native topic reader reproduced a
116.13 ms callback gap. The passive physics observer paired 1,140
observations before a shared pose, arm and clock gap made the last
bracket 103.88 ms old. Both stopped at the existing freshness limit.
Seventeen offline tests passed. No arm motion or five-object plan was
admitted. Gazebo is stopped and both shutdown latches are preserved.

The approved 7c4bc4e is on origin/main. The earlier rejected repeat
bench remains closed. Newly reviewed stationary diagnostics found
Gazebo progression gaps even with the robot alone and separate
native DDS delivery delays. The opt-in same-iteration observer reads
all 11 actual joints and cylinder/fixture poses. Twenty-six tests
and four narrow/integrated private plan sets passed. A deliberate
Gazebo pause latched the independent actuator guard.

Serial dispatch and UDPv4 were tested independently of robot settings.
The UDP capture reached 110.22 ms physics and 111.49 ms arm gaps.
No sorting run or five-object planning was admitted. All four new
Gazebo sessions are stopped and their latches are preserved.
Work remaining is to identify the server wait owner or eliminate
the step stalls. Kernel scheduler tracing is restricted in this
environment. [Diagnostic record and raw evidence](experiments/cylinder_sorting/2026-12-06_workstation/SYNCHRONIZED_STATE.md)

The approved 2d7afbe is on origin/main. Five stationary progression
configurations and the separate caller trace are complete. The
robot-only step reached 681.78 ms with a simultaneous 620 ms sampler
gap. Two 102 ms integrated waits were located at Gazebo's PostUpdate
completion barrier. The delayed worker remains unidentified.
UDPv4 and the observer remain selectable. Thirty-five offline tests
passed, with all current calibration and safety limits preserved.

Gazebo is stopped. The 100 ms gate kept sorting and five-object
planning closed. Preserve boundary_checks.jsonl and all rollbacks.
The [progression report](experiments/cylinder_sorting/2026-12-06_workstation/PROGRESSION.md)
includes the raw traces, clock audit, and native Ubuntu/UTM procedure.
Keep this investigation commit local pending push approval.
