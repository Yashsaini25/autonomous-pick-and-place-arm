# Project handoff

Last updated 2026-12-02. This is a checkpoint, not a live readback. See
`PROJECT_STATUS.md` and `experiments/cylinder_sorting/2026-12-01_batch16/`.

The qualifying cycle succeeded. Evaluation is stopped after five attempts:
four SUCCESS and one ABORTED. Trial 5 physically sorted its blue cylinder,
but reset was not confirmed. Its original outcome is unchanged; physical
summary records five verified successes from five determinate outcomes.
Never repeat or discard samples 1–5. `progress.json` retains sample 6 next
and zero automatic recoveries.

The current Gazebo cylinder was absent, and the stale MoveIt object was
removed with confirmed response. Independent readbacks found both scenes
empty; fixtures matched, gripper was open, controllers active, and arm was
0.000355 rad from saved start. No sample 6 has been spawned. The original
name-addressed remove timed out and no terminal acknowledgement was retained;
its potential delayed effect has not been ruled out. Do not spawn or move
until that hazard is resolved. `trial5_reconciliation.json` has evidence.

Runner RSS grew from 219 to 280 MiB over five trials; cause is not proven.
Callback references are now cleared on shutdown and boundary diagnostics
implemented, but neither a safe five-trial runner recycling procedure nor
stable memory across fresh sessions is validated. New reconciliation
primitives are mock-tested but are not integrated into the live reset path.
Finish those checks before resuming sample 6. Preserve all safety thresholds.

`accb005` was pushed. Commit relevant continuation work locally and ask
before pushing. Simulation only; do not restart Gazebo unnecessarily.
