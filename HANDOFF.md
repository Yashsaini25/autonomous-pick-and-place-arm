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

The verified 6 GB investigation is complete. All managed simulator
processes have stopped. Preserve all 39 pending latches. The latest
session `20261206T163649Z-9357` plus its reviewed list contains the set.
The first instrumented session's duplicate plugin evidence is retained
and excluded from timing comparisons.

A single SceneBroadcaster connection check waited 100.062 ms while
Transport service TID 9542 slept holding the same mutex. A persistent
independent scene client eliminated these measured stalls after warmup.
All nine private plans passed over the three 120-second corrected
windows. The native arm subscriber still had 336–340 ms startup gaps.
Physics progression, observer source and guest heartbeat gaps stayed
below 100 ms during those windows. The unchanged freshness gate kept
motion and five-object planning held. Continue in a reviewed stationary
session with continuous DDS receivers and the existing fault/admission
checks. Ask before pushing the investigation.
[6 GB investigation](experiments/cylinder_sorting/2026-12-06_scene_broadcaster_6gb/README.md)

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
