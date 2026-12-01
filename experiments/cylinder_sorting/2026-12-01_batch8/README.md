# Batch 8 cycle stop

The user accepted the earlier green +X 10 mm settled observation as a
contained drop. `blue_drop.json` records the approved blue center drop:
2 s position stability within 0.05 mm, floor contact, 0 mm XY offset,
and 20 mm inner clearance. The reply was unconfirmed; wall approach was not
seen in pose samples and vertical bounce could not be determined.

`reconcile.json` and `set_pose_events.jsonl` record the seeded pick reset,
including the unconfirmed reply and successful first stable-target poll.
The checked home return finished within 0.000983 rad of saved start with
0.009066 rad peak error. The temporary `one_cycle.py` then completed
pre-close and pregrasp, but stopped before descent when the immediate
endpoint readback exceeded 0.002 rad. `cycle.json` contains the phase
records; it did not record the exact endpoint difference. The recorded
controller peak error was 0.012423 rad, below the 0.02 rad tracking limit.

Read-only status after the stop found the arm 0.986769 rad from saved start
and the gripper at pre-close. The cylinder remained at the seeded pick pose.
No cycle was completed and no 20-trial batch, default change, or post-batch
real-arm layout study was started. Memory logs cover home and cycle.
