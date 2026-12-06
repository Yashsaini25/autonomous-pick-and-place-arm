# Handoff

## Current workstation state

The operator confirmed restoration to 6 GB and authorized guarded
stationary SceneBroadcaster tests. The guest reports 5,386 MiB usable
(1,030,148 KiB more than at 5 GB), four online CPUs and 4 GiB swap.
Before startup no simulator processes or active manifests were found.
All 36 pending guard IDs matched the previously reviewed set and had
durable latch files. The approved local revisions `6c79d94` and
`1a3b52a` were pushed to `origin/main`. New work stays local until
approved. Keep motion held pending sustained diagnostics and admission.

Approved commit `3f4a8ba` was verified and pushed to `origin/main`.
The continuous-subscriber study completed a staged three-object private
plan and a persistent-reader three-object private plan. A timed-out
additional plan-only repeat reached managed shutdown without cancellation
acknowledgment from the shutting-down ROS context. No actuator goals were
sent. Gazebo is stopped. Preserve all 40 pending guard records. Latest
session `20261206T171634Z-12811` plus its reviewed list contains the set.

Both already-connected arm receivers got all 34 consecutive DDS
publications in a 333 ms interval, with 33 copies of the same simulation
timestamp. The observed ROS clock and physics observer advanced. The
late Python reader separately experienced 226 ms DDS delivery latency.
The guest heartbeat also had a 180 ms interruption. Motion admission is
closed under the unchanged 100 ms freshness gate. Keep the persistent
independent scene reader as the candidate and the original path for
rollback. Next isolate the controller manager's own ROS clock and its
state timestamp path with stationary, version-matched instrumentation.
Do not retry motion admission with the current evidence. Ask before
pushing new work.
[Subscriber lifecycle study and audit](experiments/cylinder_sorting/2026-12-06_subscriber_lifecycle/README.md)

The 5 GB VM comparison is complete. The robot and primary diagnostics
used `579b8eb` with the saved handoff from `5fce875`. Four guarded
Gazebo sessions completed the stationary captures and stopped. The
last was `20261206T151832Z-8489`. The active manifest directory has
no `.tsv` sessions. Preserve all 36 pending historical and new latches.
The approved explicit push of study commit `532a62c` returned
“Everything up-to-date” after its seven committed files were verified.
Both integrated windows breached 100 ms and guest paging increased.
The historical worker trace identified SceneBroadcaster in five near-100 ms
waits. The operator's macOS sample was not aligned to those stalls.

## Preserved work

Keep the 218.88-second Batch 18E rollback profile, the qualified narrow
platform at `bdcb02b`, the single-object demo, the accepted integrated
geometry and `boundary_checks.jsonl`. The [6 GB progression report](experiments/cylinder_sorting/2026-12-06_workstation/PROGRESSION.md)
and [integrated workstation record](experiments/cylinder_sorting/2026-12-06_workstation/README.md)
link the earlier timing evidence and protected stops.

Batch 19 is closed with all 20 original samples attempted once.
See the [Batch 19 report](experiments/cylinder_sorting/2026-12-05_batch19_continuation/REPORT.md)
and [presentation demo](experiments/cylinder_sorting/2026-12-06_presentation_multi_object/README.md).
The upload ZIP is `batch19_review.zip` at the workspace root.
Detailed continuity remains in `PROJECT_STATUS.md` and the previous
handoff at `5fce875`.
