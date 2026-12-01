# Batch 11 held-state movement stop

`checks.md` is the requested pre-motion table. The temporary wrapper
replaces the 0.002 rad closure endpoint test with the specified stable jaw
gap, <0.5 mm cylinder XY and ≤0.01 rad per-joint contact checks. Free-space
and opening tolerances remain unchanged. It also adds a conservative 4 mm
live FK attachment-deviation guard during carry. `dry_closure.json`,
`dry_carry_monitor.json` and `dry_settling.json` record mocked boundary
checks; no controller goal was sent.

The held-state dry run verified fixtures, arm, gripper and controllers. The
first cylinder readback was 0.097946 mm from the supplied held pose. A
second readback during preparation exceeded the 0.1 mm stop and the dry
run stopped before closure-gate completion or motion. A fresh independent
readback measured 0.108945 mm from that supplied pose. `held_gate_dry.json`
contains the initial readback and stop reason.

Following the user's request to continue, `held_drift.csv` recorded 101
read-only samples over 10 s. The cylinder moved 0.001643 mm during that
trace and ended 0.139655 mm from the supplied held position. The cause is
not established. No arm, gripper, scene or pose command was sent in this
batch. The arm remains at descent, the gripper closed, and the 0.1 mm
movement stop remains in force. No first lift or later cycle phase ran.
