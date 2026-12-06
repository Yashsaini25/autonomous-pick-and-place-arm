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

Workstation baseline 992006f and lift correction 2853e1a are on
origin/main. Preserve the accepted geometry, both earlier failure
archives, bdcb02b and Batch 19. The integrated workstation has no
completed sorting qualification.

The authorized early-dispatch run in Gazebo session
20261206T072252Z-9959 passed both lift gates (4.996 and 24.983 mm).
Its first snapshot was 66 ms ahead of last action feedback. Carry
was cancelled and became stationary after the 4 mm attachment
monitor recorded 4.110104 mm. Carry pose stamps lagged controller
feedback by 826–1767 ms. Time-aligned offline comparisons gave
0.0058–0.0073 mm residuals, with a 0.020 mm stopped-pose residual.
No cylinder was placed. Five-object planning and motion were not
admitted. Gazebo is stopped and the evidence is preserved.

See the [carry stop record](experiments/cylinder_sorting/2026-12-06_workstation/CARRY_STOP.md).
Before requesting a fresh qualification, review a time-aligned carry
monitor with the unchanged 4 mm threshold. New motion requires approval.
Ask before pushing the qualification evidence commit.
