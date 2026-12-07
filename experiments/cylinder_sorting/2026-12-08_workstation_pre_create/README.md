# Stationary pre-create timing capture

This local variant repeats the six-fixture initial-world startup with
`--wait-for-assets`. After guard readiness it runs the existing MoveIt
collision checks, tray-clearance checks, and independent Gazebo fixture
pose readback. It records a monotonic start and end for each check and
returns before any create or scene mutation. It then invokes managed
shutdown. The stationary interlock, memory protections and 100 ms
freshness criterion stay in place.

From the repository root, use a fresh output path and the exact reviewed
guard list for this host.

```bash
bash experiments/cylinder_sorting/2026-12-08_workstation_startup_clock/run.sh \
  "$preview" "$reviewed" --dry-run --postupdate --initial-arm --three-color \
  --initial-fixtures --pre-create-only
```

The live variant requires separate authorization. The PostUpdate worker
profiler's socket is bound before launch. The harness verifies the
installed Gazebo binary and profiler hashes, checks the mapped profiler,
and requires a fresh worker coverage record and a main-thread scheduler
sample before verification. The scheduler reads `/proc` state,
`schedstat` and the exposed wait channel at approximately 8 ms intervals.
The capture validates that scheduler samples bracket the verification
window and retains the raw timing and shutdown evidence.

After a live capture, use `align.py RUN_DIRECTORY` to group gaps over
100 ms and join them to the timed checks, recorded worker callbacks,
start and completion barrier spans, and scheduler samples. The existing
profiler emits completion waits of at least 20 ms plus periodic coverage.
An interval without an overlapping packet leaves worker attribution
unavailable. The scheduler's `R` state includes both executing and
runnable threads. Use sampled CPU and runnable-wait counter deltas
alongside the observed states and wait channels. A kernel-hidden wait
channel or a gap between samples limits the inference.
