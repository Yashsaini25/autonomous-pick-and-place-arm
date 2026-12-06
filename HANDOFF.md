# Handoff

## Current workstation state

The operator is restoring the VM allocation from 5 GB to 6 GB with all
other virtualization settings unchanged. Keep Gazebo stopped and hold
all investigation until the operator returns after reboot and gives
fresh direction. This checkpoint was recorded before the reboot.

The 5 GB VM comparison is complete. The robot and primary diagnostics
used `579b8eb` with the saved handoff from `5fce875`. Four guarded
Gazebo sessions completed the stationary captures and stopped. The
last was `20261206T151832Z-8489`. The active manifest directory has
no `.tsv` sessions. Preserve all 36 pending historical and new latches.
The operator approved study commit `532a62c`. Its committed file
list was verified, the push succeeded, and `origin/main` resolves
to that commit.

Both integrated windows breached 100 ms despite guest heartbeat maxima
under 10 ms. The observer source gap reached 123.12 ms. The separate
worker trace identified `SceneBroadcaster::PostUpdate` in five
approximately 100 ms barrier waits. Its internal wait owner is unresolved.
The worker trace also saw a broader guest interruption. Guest available
memory reached 1,503.9 MiB in the matched observer window. Retain the
1.5 GiB memory warning, 1 GiB mandatory floor, runner memory guards and
all freshness, actuator, tracking, lift and attachment thresholds.
[5 GB report and evidence](experiments/cylinder_sorting/2026-12-06_workstation_memory_5gb/README.md)

Keep three-object execution and five-object planning and execution held
until sustained representative monitoring and the required fault and
admission checks pass. Any future simulated startup must name the exact
reviewed stopped guard IDs and preserve their files. The latest managed
session's `prior-stopped-guards.txt` plus its own ID contains the current
set. Check live state again before use. Correlate the UTC windows in the
report with the operator's macOS observations. If stationary diagnosis
continues, time the blocking path inside `SceneBroadcaster::PostUpdate`
using the verified Gazebo build before considering any mitigation.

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
