# Handoff

## Current workstation state

Gazebo remains stopped. The operator intends to restore the VM to
6 GB with four cores. The latest instruction permits offline source
analysis and diagnostic development. Live startup and stationary
validation require fresh operator authorization after reconfiguration.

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

The installed Transport binary sleeps for 100 ms under
`NodeShared::mutex` on several new-endpoint paths. SceneBroadcaster's
publisher checks acquire that mutex. Live attribution remains open.
The [offline investigation](experiments/cylinder_sorting/2026-12-06_scene_broadcaster/README.md)
has a version-checked replacement plugin, bounded capture, owner probes
and a stationary comparison procedure. Offline build, plugin registration
and local trace checks passed. Kernel tracing needs approved access.

After operator confirmation and fresh authorization, verify 6 GB, four
CPUs, and the reviewed stopped guard IDs from the last managed session's
`prior-stopped-guards.txt` plus its own ID. Compare stock and instrumented
stationary windows and then persistent versus fresh scene query clients.
Retain all feedback, actuator, clock, memory and interlock protections.
Hold three-object qualification until representative monitoring and the
required checks pass. Five-object planning follows a successful
three-object qualification. Ask before pushing this investigation.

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
