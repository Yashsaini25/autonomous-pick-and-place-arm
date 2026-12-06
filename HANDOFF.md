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

The integrated workstation baseline 992006f is on origin/main and is
not live-qualified. Preserve it, the bdcb02b rollback and Batch 19.
The 430 × 400 mm layout is accepted. The original first-lift stop
recorded 0 mm rise, then Gazebo later showed about 5 mm.

Fresh session 20261206T070702Z-7555 passed scene synchronization and
three private plans. Its protected stop captured physical rise of
about 5.001 mm. The full-state snapshot was 124 ms newer than the
last action-feedback stamp and exceeded the 100 ms timestamp gate.
No carry or placement occurred. Five-object planning and motion
remain gated on a completed three-object qualification.

The local correction dispatches the snapshot at action-result
observation while the normal endpoint validation proceeds. The same
time, displacement and tracking limits apply. Four regression tests
and a read-only scheduling test passed. Gazebo is stopped. New motion
requires authorization. Start a fresh guarded three-object run with
the same workstation and preserve both historical stops and latches.
See the [lift evidence](experiments/cylinder_sorting/2026-12-06_workstation/LIFT_DIAGNOSTIC.md).
Ask before pushing the qualification follow-up commit.
