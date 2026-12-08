# Stationary CPU affinity comparison

The two cases use the same preloaded three-cylinder world, joint-axis
and scene checks, observer preflight, private plans and returns,
Update profiler, and scheduler sampler. They retain the 100 ms guard
and use the existing managed shutdown.

Use the same saved initial-scene layout for both cases and a fresh
directory for each preview.

```bash
for affinity_case in default pin:3; do
  bash experiments/cylinder_sorting/2026-12-08_workstation_startup_clock/run.sh \
    "$preview-$affinity_case" "$reviewed" --dry-run --update --initial-arm \
    --three-color --initial-fixtures --initial-cylinders \
    --retry-joint-axis-readback "$layout" "$affinity_case"
done
```

After guard readiness and a fresh validated Update packet, the
launcher verifies the managed process identities and effective masks.
Default leaves the masks at the effective guest set. The pinned case
restricts the profiled simulation TID to vCPU 3 and the MoveIt process
tree to vCPUs 0–2. Staging verifies and applies 0–2 before executing
the station process, so its planning children inherit that mask. The
launcher checks all other Gazebo threads retain 0–3. It checks again
after the workload. Kernel tasks, Gazebo workers and unrelated
processes can still use vCPU 3.

Live captures require authorization. Review the first capture's
verified stop and any new latch before the second launch. After both
captures, run `compare.py DEFAULT_RUN PINNED_RUN`. It checks matched
layouts and binaries and compares staging, preflight and planning
runnable-wait counter deltas, sampled states and channels, recorded
Physics wall and CPU times, and the count and maximum of arm DDS
publication gaps over 100 ms. The Update profiler emits slow batches
and periodic samples. Report callback maxima as observed in those
packets, with the packet counts and scheduler sample spacing.
