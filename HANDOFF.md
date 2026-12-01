# Project handoff

Last updated 2026-12-02. This is a checkpoint, not live state; recheck
`scripts/status.sh`, memory and Git before acting. Detailed evidence is in
`PROJECT_STATUS.md` and `experiments/cylinder_sorting/2026-12-01_batch16/`.

## Goal and current state

Complete and evaluate simulated sorting of seeded colored cylinders. No
qualifying sorting cycle or evaluation trial has completed. Batch 16 and
simulator restart are authorized for Gazebo only; ask before pushing new work.

The second controlled headless cylinder startup succeeded; all three bins,
table and red sample 1 matched Gazebo and MoveIt, with no cube objects or
attachments and active controllers. A checked return finished at 0.000920 rad
saved-start error with 0.009062 rad peak arm tracking. Recheck before motion.

A previous-boot global OOM killed a Python process; two Python processes
accounted for about 4.1 GiB resident and swap was exhausted. Their commands
and growth causes remain unknown. The Batch 16 wrapper needs completion and
review. Keep the 1 GiB memory stop,
1.5 GiB warning, all existing mandatory safety stops, and do not run concurrent
large planning jobs. Startup memory was 2850 MiB available before and 2468 MiB
at the second status check.

## Next steps

- Finish validating the phase-based wrapper: actual-pose collision and
  orientation checks, recovery accounting, failure and interruption paths,
  synchronized records, and trial-level memory measurements. The preliminary
  mock checks pass but do not establish readiness for live trials. Audit the
  planning-time memory watchdog and investigate growth before the evaluation.
- Preserve the 0.06 rad moving-gripper, 0.01 rad held-gripper and 0.02 rad arm
  limits. Do not treat 23 mm jaw gap as proof of physical contact. The Batch 15
  record lacks a synchronized closure trace; do not claim a full replay.
- After all requested checks pass, independently verify the scene and execute
  the approved sample-1 qualifying cycle. Only if it succeeds, run the seeded
  20-trial evaluation with at most three batch-wide recoveries, preserving
  failed and aborted trials. Save records incrementally and stop on mandatory
  conditions. Do not physically attach the cylinder in Gazebo.
- Keep experiment evidence and milestones current. Commit relevant work locally
  and request approval before pushing the new commit. Preserve unrelated
  untracked files, backups and transcripts.
