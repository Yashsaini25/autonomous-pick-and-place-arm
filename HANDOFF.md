# Project handoff

Last updated: 2026-12-01, after Batch 15 stopped. Read this first when
resuming. `PROJECT_STATUS.md` has detailed history and evidence. This is a
checkpoint, not a live readback: verify current state before acting.

## Goal

Build and evaluate a simulated robot that picks colored upright cylinders
and drops them into matching open bins. The intended 20-trial evaluation
has not started.

## Current stop and next step

- Batch 16 is approved for simulation, including scene recovery and a
  qualifying cycle after wrapper checks pass. A VM restart restored the
  cube scene; no Batch 16 motion or reset has run. The untracked Batch 16
  wrapper has validation gaps and is not ready for motion. See
  `experiments/cylinder_sorting/2026-12-01_batch16/AUDIT.md` for live
  snapshot, evidence limits and exact outstanding checks. Recheck live
  state before acting. Ask before pushing the Batch 16 commit.
- Read-only checks at 2026-12-01 18:24–18:25 UTC found the original cube
  scene, all controllers active, the gripper open, and the arm 0.000900 rad
  from saved start. This differs from the Batch 15 stop; the cause of the
  scene change is unknown. Recheck live state before acting. The closure
  guard stop still needs a reviewed recovery and approval before motion or
  scene reset; do not start the qualifying cycle or 20-trial batch.
- Batch 15's fresh qualifying cycle stopped during closure: the gripper
  reached 22.681 mm at the 23 mm switch, then tracking error reached
  0.014545 rad, exceeding the requested 0.01 rad post-switch guard.
  Cancellation was confirmed; no lift or sorting trials ran. Last readback:
  arm at descent (0.972570 rad from saved start), gripper partly closed,
  cylinder at sample-1 pick pose, fixtures in place, controllers active.
  Hold still and review recovery; do not loosen the contact guard.
- Batch 15 approved and completed recovery from the Batch 14 stop: the
  gripper opened with 0.031 rad peak tracking, and the arm returned to
  saved start within 0.000302 rad. The escaped cylinder was moving before
  deletion. A red sample-1 cylinder was spawned and independently verified
  at (-0.017195747, 0.139312161, 0.049999170) m in Gazebo and MoveIt.
  These are observations, not guarantees about a later VM session.
- The corrected wrapper and tests are under `2026-12-01_batch15`. The
  automatic recovery and resumable 20-trial runner have not been live
  validated. Do not start the 20-trial batch; the qualifying cycle did
  not pass.
- Batch 14 recovery was approved and began. Fixtures and closed-empty
  gripper were checked; opening and an OMPL return passed dry validation.
  The actual opening was cancelled at 0.020439 rad gripper tracking error,
  exceeding the wrapper's 0.02 rad guard; cancellation was confirmed.
  The gripper is partially open, arm still at carry height, cylinder far
  away, and controllers were active at that readback. Batch 15 subsequently
  corrected the guard and completed the recovery and cylinder reset above.

- Batch 12 lifted the cylinder 4.997 mm, then 24.983 mm total, and stopped
  before carry on stale arm feedback. Batch 13 sent no motion commands.
- During Batch 13 read-only preparation, the cylinder escaped and was last
  observed moving on the ground far outside the bins. The arm was at carry
  height, the gripper closed, and all controllers active at the last check.
  The shared MoveIt cylinder may not match Gazebo. A VM restart can change
  the entire scene; do not assume these observations are still current.
- Batch 14 superseded the earlier outside-bin stop with a user-approved
  recovery plan and a limited automatic-recovery rule. The subsequent
  opening-guard trip was resolved in Batch 15.
- The Batch 13 temporary wrapper in
  `experiments/cylinder_sorting/2026-12-01_batch13/` is unfinished and
  unvalidated for motion; some files are untracked. Do not run it for
  motion as-is. Historical experiment records are under
  `experiments/cylinder_sorting/`.

## Continuation rules

- Read `PROJECT_STATUS.md`, check `git status`, inspect relevant experiment
  records, and independently verify live simulator state as needed. Report
  differences instead of assuming that older readings or permissions apply.
- Fixed scene objects have a 0.1 mm displacement stop; the held cylinder has
  its separately specified 0.5 mm XY guard before first lift. Preserve all
  other user-specified motion, collision, controller, joint-limit, and memory
  stops from the approved batch. Do not loosen limits without approval.
- Batch 14 permits at most three automatic recoveries for persistent stale
  stationary feedback, lost/misplaced cylinders, failed first lifts, and
  missed bins, subject to the user's stated stationary/fixture checks and
  mandatory safety stops. Record failed versus aborted trials separately.
- An unconfirmed `set_pose` is not itself failure: for stable targets poll
  independent Gazebo readback every 0.5 s for up to 20 s, with 0.1 mm
  tolerance, recording replies and delays. Transient drop tests use their
  separately specified settled-pose criterion.
- Keep results and stops in `PROJECT_STATUS.md`; update this handoff at
  milestones and before potentially long steps. Never put credentials,
  unrelated work, local backups, or session transcripts in commits.
- The user asked for approval before pushing Batch 13 results; that record was
  approved and pushed. Check the latest user instructions for future pushes.
