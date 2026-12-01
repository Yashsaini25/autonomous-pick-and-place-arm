# Project handoff

Last updated: 2026-12-01, after Batch 14 recovery stopped. Read this first when
resuming. `PROJECT_STATUS.md` has detailed history and evidence. This is a
checkpoint, not a live readback: verify current state before acting.

## Goal

Build and evaluate a simulated robot that picks colored upright cylinders
and drops them into matching open bins. The intended 20-trial evaluation
has not started.

## Current stop and next step

- Batch 14 recovery was approved and began. Fixtures and closed-empty
  gripper were checked; opening and an OMPL return passed dry validation.
  The actual opening was cancelled at 0.020439 rad gripper tracking error,
  exceeding the wrapper's 0.02 rad guard; cancellation was confirmed.
  The gripper is partially open, arm still at carry height, cylinder far
  away, and controllers were active at the last readback. No return or
  reset was performed. Hold still pending review of that guard trip; it
  was not one of the user's specified automatic recovery events.

- Batch 12 lifted the cylinder 4.997 mm, then 24.983 mm total, and stopped
  before carry on stale arm feedback. Batch 13 sent no motion commands.
- During Batch 13 read-only preparation, the cylinder escaped and was last
  observed moving on the ground far outside the bins. The arm was at carry
  height, the gripper closed, and all controllers active at the last check.
  The shared MoveIt cylinder may not match Gazebo. A VM restart can change
  the entire scene; do not assume these observations are still current.
- Batch 14 superseded the earlier outside-bin stop with a user-approved
  recovery plan and a limited automatic-recovery rule. The subsequent
  opening-guard trip above is the current reason for holding still. Do
  not retry motion or reset the scene until it is resolved.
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
