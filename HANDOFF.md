# Handoff

Batch 16 is stopped after sample 10 was ABORTED during pickup planning, before motion: the 40 mm descent failed a private collision check. The collision pair is not recorded. Samples 1–10 are preserved; sample 11 is next unattempted. Trial 5 remains ABORTED with verified physical SUCCESS. Overall 5/10 complete protocol and 8/8 determinate physical successes; two physical outcomes unknown. All 3 authorized automatic recoveries were used after trials 6, 7 and 9. Do not repeat sample 10 or start further recovery/motion without a reviewed plan and authorization beyond the exhausted limit.

At last independent readback the arm was at saved start within 0.000366 rad, gripper open, controllers active, no attachments, fixtures synchronized, and 2455 MiB available. The sample 10 green cylinder remains seated as `sorting_cylinder_20261129_010_8f56fe6ee29a43f2a825433a7f9bbf77`; Gazebo and MoveIt agree. Check live state again before acting.

Unique-name production reset and controlled exact-name isolation were validated; sample 8 completed the full cycle and reset. Reset readback timeouts caused trial 7 and 9 aborts; bounded polling and separate transport nodes were added, but their cause remains unconfirmed. Focused tests passed. See latest PROJECT_STATUS.md section and Batch 16 trial, recovery and progress files for details. No grasp parameters or physics were changed.
