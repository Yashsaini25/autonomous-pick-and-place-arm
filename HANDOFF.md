# Project handoff

Last updated 2026-12-02. Check live state before acting. Detailed evidence is
in `PROJECT_STATUS.md` and `experiments/cylinder_sorting/2026-12-01_batch16/`.

Qualifying succeeded. Evaluation is stopped after five attempts: four SUCCESS
and one ABORTED. Trial 5 physically sorted its blue cylinder but reset failed;
its ABORTED outcome is preserved. Sample 6 is next and no recoveries were used.
Gazebo and MoveIt last agreed the cylinder was absent; fixtures matched, the
gripper was open, controllers were active and arm error was 0.000355 rad.

Gazebo Sim 10 upstream source resolves the old name-only removal by exact
scoped name and type, so a fresh unique name isolates a new model. This is
source inspection, not a live delayed-request test. A durable instance ledger,
explicit pose/collision identity propagation and status support have been
started. The production unique-instance spawn/reset, full identity flow,
recovery, restart safety and five-trial runner recycling remain unvalidated.
The runner is deliberately gated and its reset disabled until these are done;
do not start sample 6 or alter the scene yet.

Runner RSS grew 219–280 MiB over five trials; the cause is not established.
Maintain the memory watchdog, three-recovery limit and all existing motion
and collision stops. Never repeat or discard samples 1–5. Simulation only.
`ce1e9ac` was pushed; ask before pushing the next commit.
