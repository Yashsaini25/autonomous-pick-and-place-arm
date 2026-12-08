# Update timing repeat with the saved three-cylinder layout

Use a fresh output directory, the exact reviewed latch list, and the
saved initial scene layout from the preloaded-cylinder capture.

```bash
bash experiments/cylinder_sorting/2026-12-08_workstation_startup_clock/run.sh \
  "$preview" "$reviewed" --dry-run --update --initial-arm --three-color \
  --initial-fixtures --initial-cylinders --retry-joint-axis-readback "$layout"
```

The generated world matches the previous world apart from the
recorder socket paths. The launcher uses `--wait-for-assets`, checks
the Update profiler and Gazebo binary hashes, and requires a fresh
`update_coverage` packet from the registered server after guard
readiness. It starts the existing Gazebo main-thread scheduler sampler
before staging and retains samples through the end of BLUE-1.

The same stationary checks, 100 ms freshness criterion and private
planning and return-path checks apply. The station marks feedback
receiver construction, the initial feedback wait, and the full
GREEN-1, RED-1 and BLUE-1 checks on the monotonic timeline. The
launcher verifies the create-free Gazebo request audit and follows
managed shutdown. Live capture requires separate authorization.

Run `align_update.py RUN_DIRECTORY` after capture. It joins arm,
observer and physics gaps over 100 ms to the timed workload and any
captured Update callbacks. Each overlapping callback retains its full
wall and thread CPU time and the sampled scheduler states, wait
channels and counter deltas. Unassigned Update time stays in the
report. The existing profiler records Update batches of at least
20 ms and periodic coverage. Missing packets or scheduler samples
limit attribution.
