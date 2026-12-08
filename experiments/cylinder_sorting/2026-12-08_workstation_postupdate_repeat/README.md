# Stationary PostUpdate repeat

Use the reviewed latch list and `initial-scene-layout.json` from the full
default-DDS reference run. Keep its `timeline.txt` next to the layout. The
runner derives the post-plan recording target from `planning_end` to
`capture_stop_requested` in that timeline. The reference interval is
1,401,521,486 ns. The repeat preserves the normal plan cleanup and keeps
recording for at least the reference interval.

```bash
bash experiments/cylinder_sorting/2026-12-08_workstation_startup_clock/run.sh \
  "$new_output_dir" "$reviewed_guards" --dry-run --postupdate --initial-arm \
  --three-color --initial-fixtures --initial-cylinders --retry-joint-axis-readback \
  "$reference_run/initial-scene-layout.json" default default-dds --full-plan-only
```

The guarded workload uses default Fast DDS and CPU affinity, the same
preloaded world and controller and Transport libraries, and the 100 ms
guard. It verifies fresh PostUpdate coverage from the registered server
and main-thread scheduler samples before staging. It then runs the scene
checks, live observer preflight, and all three private plans and returns.
The timing receivers remain active through the managed stop. A live run
requires authorization and a fresh output directory.

```bash
python3 experiments/cylinder_sorting/2026-12-08_workstation_postupdate_repeat/align_barriers.py \
  align "$completed_run" > "$completed_run/barrier-alignment.json"
```

The report gives raw phase bounds on the common monotonic timeline and
joins worker packets by iteration and time. It lists start and completion
barrier entry and release, worker wake and arrival, callback wall and
thread CPU time, and main-thread scheduler samples and counter deltas.
Barrier overlap is calculated as a union of measured intervals within each
freshness gap. The remainder is time outside the recorded barriers.

The existing profiler emits when the completion wait reaches 20 ms and
once per 1,024 cycles for coverage. An uncovered interval therefore leaves
the possibility of a shorter completion barrier, a start-barrier delay
without a slow completion packet, or other work. Sampled futex sleep shows
the main thread was blocked at that instant. The scheduler record alone
does not identify its wait site or lock owner.
