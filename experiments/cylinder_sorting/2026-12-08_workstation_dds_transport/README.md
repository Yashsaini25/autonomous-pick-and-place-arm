# Stationary Fast DDS transport comparison

Use the initial-arm world with all six fixtures and three cylinders preloaded
from the same saved layout. Both cases use default CPU affinity, the same
verified controller and Gazebo Transport libraries, the same Update profiler
and scheduler sampler, and the existing 100 ms guard. The stationary workload
checks the joint axes, Gazebo and MoveIt scenes, and live same-iteration observer
preflight. It stops before private planning or trajectory execution.

From the workspace, use the same invocation for each case. Choose a new output
directory under `logs/` each time and reuse the exact reviewed guard list and
saved three-cylinder layout.

```bash
bash experiments/cylinder_sorting/2026-12-08_workstation_startup_clock/run.sh \
  "$output" "$reviewed_guards" --dry-run --update --initial-arm --three-color \
  --initial-fixtures --initial-cylinders --retry-joint-axis-readback \
  "$saved_layout" default "$case"
```

Use `default-dds` to leave `FASTDDS_BUILTIN_TRANSPORTS` unset and `udpv4` to
set it to `UDPv4`. Both use `rmw_fastrtps_cpp`. The launcher sets the case
before running either ROS receiver or starting the managed stack. It records
the inherited environment and PID/start tick of both receivers before launch.
The managed launcher records the one-shot robot-stack process while it is
alive and saves its exit status. Before staging, the audit verifies the live
identities and DDS settings of the same receivers and the managed processes.
It accepts the exited robot-stack launcher only when the startup record
matches the registry, all three spawner logs confirm clean activation and
exit, and a fresh controller-manager probe confirms all three are active.

Use `--launch` only after approval. After the first case, verify the managed
pause and full shutdown and review the new latch before preparing the exact
reviewed list for the second case. Preserve the original latch records.

```bash
python3 experiments/cylinder_sorting/2026-12-08_workstation_dds_transport/compare.py \
  "$default_capture" "$udp_capture"
```

The report groups DDS source-to-receipt delays by receiver, stream, and phase
using the DDS receipt time to assign phases. It includes counts, median,
95th-percentile, maximum, and delays over 100 ms. Samples without valid DDS
timestamps are counted separately. Observer source gaps use the Gazebo
observer's monotonic source timestamp and are reported independently.
The raw phase, clock, heartbeat, and scheduler traces remain available for
aligning any violations. Use the existing complete-capture audit for the
full freshness result, including callback gaps and simulation progression.
