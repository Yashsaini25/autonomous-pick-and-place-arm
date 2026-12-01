# Batch 14 recovery stop

`preflight.py` and `preflight.json` record the read-only fixture, gripper,
and collision checks. `recovery.py --dry-run` validated opening and a
private OMPL path; see `recovery_dry.json`. The `--execute` invocation
cancelled opening at 0.020439 rad gripper tracking error, above the
wrapper's 0.02 rad guard. Cancellation was confirmed; no arm return or
reset was commanded. See `recovery.json` and `PROJECT_STATUS.md`.

The scripts import the unfinished Batch 13 temporary wrapper from its
untracked experiment folder. They are not approved for reuse without
review of the stopped state and the complete dependency chain.
