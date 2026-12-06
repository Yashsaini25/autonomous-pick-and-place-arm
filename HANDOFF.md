# Handoff

Gazebo is stopped in the unchanged UTM 6 GB, four-vCPU guest. No active
managed manifests were present. Approved controller-clock commit
`5902a92` was verified and pushed to `origin/main`. The latest measured
controller clock lag was up to 8 ms and did not explain the earlier
333 ms repeated timestamp event. Installed controllers and upstream PR
#3684 are unchanged. Motion remains held.
[Controller-clock study](experiments/cylinder_sorting/2026-12-06_controller_clock/README.md)

The native Ubuntu comparison guide and portable build tooling are ready
for review. The three packages, diagnostics and 66 targeted tests passed
offline from a clean ARM64 checkout. Destination dependencies, live
plugin loading and stationary measurements require a new machine and
approval. The next authorized step would be the destination setup and
registry review, followed by matched guarded stationary collection.
Ask before pushing this work or starting any migration, live test or
motion. Keep the 100 ms, 4 mm and 0.02 rad thresholds and all protections.
[Native comparison guide](experiments/cylinder_sorting/2026-12-07_native_ubuntu/README.md)

All 41 pending guard IDs matched the last reviewed list plus session
`20261206T174235Z-15338`, and every record has a durable latch. The local
checksum-verified source archive under
`logs/native-ubuntu-source-evidence-20261207/` also preserves the working
`boundary_checks.jsonl`. Keep this as historical evidence outside any
destination registry. Preserve Batch 19, all demonstrations, the 218.88 s
Batch 18E and narrow-platform `bdcb02b` rollback profiles, accepted
workstation geometry, and all prior records. Detailed continuity remains
in [PROJECT_STATUS.md](PROJECT_STATUS.md).
