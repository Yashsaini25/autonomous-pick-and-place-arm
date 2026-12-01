# Project handoff

Last updated 2026-12-02. This is a checkpoint, not a live readback. See
`PROJECT_STATUS.md` and `experiments/cylinder_sorting/2026-12-01_batch16/`.

The Batch 16 qualifying cycle succeeded. Evaluation is stopped after five
attempts: four SUCCESS and one ABORTED. Trial 5 physically settled in the
blue bin and returned home, but its cylinder-removal reply was unconfirmed;
Gazebo subsequently showed no cylinder while MoveIt still had one. The arm
was open and 0.000355 rad from saved start, controllers active and fixtures
matched at the latest check. Do not move or reset until independently
rechecking the scene and reviewing recovery. `progress.json` is stopped with
sample 6 next; never rerun or discard the recorded sample 5.

Runner RSS grew at every trial boundary: 219.0, 241.3, 254.3, 266.4 and
279.6 MiB. The batch must remain paused while this growth is investigated;
the original automatic growth threshold missed it. The threshold was revised
but has not been live validated. System memory stayed above the 1 GiB stop.

The user authorized Gazebo simulation only and requested a pause for concerning
memory growth. Preserve all tracking, collision, freshness and memory stops;
no physical attachment in Gazebo. `779a991` was pushed. Commit current
relevant work locally and ask before pushing it. One clean end-to-end startup
has been demonstrated; another is not a prerequisite.
