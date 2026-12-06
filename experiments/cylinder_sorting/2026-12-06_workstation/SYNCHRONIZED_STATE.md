# Same-iteration Gazebo state and feedback timing

The operator approved renewed investigation. Commit `7c4bc4e` was
verified and pushed before development began. The prior repeat-bench
rejection and every previous record were preserved. This investigation
used newly reviewed stationary diagnostics. The workstation remains
unqualified and the narrow-platform demonstration at `bdcb02b` remains
available for presentation.

## What differs between the two scenes

The same arm, Gazebo 10.5.0 physics, 1 ms update step, actuator profile,
gain 0.2 controller, 100 Hz controller manager and qualified speed
configuration were used throughout. Counts from the unchanged generated
fixture and cylinder SDFs exclude the common robot and world ground.

| Three-cylinder layout | Models | Links | Collision elements | Visuals |
| --- | ---: | ---: | ---: | ---: |
| Qualified narrow platform | 7 | 7 | 19 | 43 |
| Integrated workstation | 9 | 9 | 21 | 456 |

The integrated fixture colliders add the baseboard and mount. The larger
pickup deck and extended five-piece trays increase the collision
envelopes. The extra grid, labels and calibration marks contribute
visual entities. Stationary native full-pose delivery carried up to
505 entries and 30,388 bytes in the integrated capture. The corresponding
narrow capture carried up to 88 entries and 4,959 bytes. Pose-vector
counts describe the messages delivered during the capture.

Archived green carries also show the difference between controller
action feedback and the higher-rate controller state topic. The
qualified narrow carry logged 212 action feedback records over 10.58
wall s, for 19.95 Hz and a maximum wall interval of 165.45 ms. Its
logged Gazebo pose stamps advanced 7.855 s and the action message
simulation stamps were unavailable. The earlier protected integrated
carry logged 48 action feedback records over 2.28 wall s, for 20.60 Hz
and a maximum wall interval of 129.23 ms. The new tests measured
controller-state and joint-state topics independently of action results.

## Passive timing comparison

Each capture recorded monotonic time at Gazebo pre-update and physics
post-update, at the in-server pose callback, at the external native
pose callback, and at the collector. Independent ROS callbacks carried
simulation timestamps as well as wall arrival times. The timing sampler
recorded process-group CPU use, memory, and the Gazebo server thread's
Linux scheduling counters. The planner produced private collision plans
without sending controller goals. Replays preserve the observed arrival
order and apply the workstation URDF forward kinematics at a stationary
reference.

| Capture | Physics packets | RTF | Physics gap p99 / max, ms | Arm state Hz per sim s | Max arm gap, ms | Max advancing clock gap, ms | Gazebo CPU % of one core / RSS MiB |
| --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| Robot only, 45 s | 4,335 | 0.963 | 13.92 / 112.28 | 100.00 | 111.87 | 102.61 | 71.14 / 199.79 |
| Narrow scene, private planning, 60 s | 5,570 | 0.928 | 16.03 / 114.39 | 99.59 | 339.19 | 101.72 | 78.29 / 199.79 |
| Integrated scene, default scheduling, 90 s | 7,010 | 0.779 | 28.34 / 136.45 | 100.00 | 136.89 | 114.58 | 85.54 / 214.91 |
| Integrated scene, serial post-update, 90 s | 6,944 | 0.772 | 34.51 / 141.56 | 99.66 | 338.13 | 115.22 | 81.52 / 214.91 |
| Integrated scene, serial and DDS UDPv4, 90 s | 8,564 | 0.951 | 15.76 / 110.22 | 100.00 | 111.49 | 103.23 | 89.55 / 212.43 |

The raw summaries give percentile distributions, counts, actual
intervals and resource samples. Other guest processes varied across
runs. The minimum available memory ranged from about 1.14 to 2.14 GiB.
No CPU quota throttling or guest-reported CPU steal was observed in the
scheduler trace. Host CPU pressure and ordinary kernel runnable wait
were present. These measurements cannot account for the hypervisor's
scheduling decisions.

Three distinct gaps occurred.

- **Gazebo progression.** With the robot alone, at monotonic
  20055.071892 s the ROS clock showed simulation 73.939 s. It took
  102.61 ms to deliver the next adjacent simulation step. The nearby
  physics, native pose and control-state publications fell quiet. In the
  integrated run the 136.45 ms physics interval began at 20268.132794 s
  and ended at 20268.269244 s. The server's main thread was sampled
  sleeping in `futex_do_wait` at consecutive polls from roughly 5.5 to
  105.8 ms after the start. Its recorded runnable-wait counter barely
  advanced during that segment. The next recorded pre-to-post
  processing took 1.74 ms. This locates the major delay between
  successful simulator updates. The sampled wait channel does not
  identify the lock owner.
- **Gazebo pose delivery.** During another robot-only gap, the full
  pose at simulation 42.960 s reached the in-server callback at
  20023.294238 s and the external subscriber at 20023.384589 s.
  Physics and controller-state publication continued through that
  90.35 ms delay. The maximum same-stamp full-topic callback separation
  reached 98.12 ms in the narrow capture and 97.66 ms in the integrated
  capture. Python received already-delayed records from the external
  subscriber. The in-server callback is a publication proxy and cannot
  separate every transport scheduling event.
- **ROS feedback.** A serial-policy probe recorded a 336.90 ms gap
  directly in an independent C++ arm-state subscriber. Clock and
  physics observations continued. ROS arm publication sequence advanced
  from 18754 to 18770 between the delivered samples. The later sample
  spent 172.74 ms between its DDS source and receive timestamps, then
  0.13 ms from DDS receive to the C++ callback. Across 3,042 arm records
  the p99 for these two intervals was 2.88 ms and 1.34 ms, respectively.
  The matched p99 C++-to-Python callback interval was 3.76 ms. The
  DDS metadata and publication sequence locate this tail before the
  Python executor. The samples do not establish an exact SHM or network
  mechanism. [Fast DDS metadata implementation](https://github.com/ros2/rmw_fastrtps/blob/lyrical/rmw_fastrtps_shared_cpp/src/rmw_take.cpp)

Gazebo 10.5 supports running read-only post-update callbacks sequentially
through the `parallel_postupdates` world policy. It removes the parallel
worker barriers from the dispatch path. The probe confirmed that
pre-update and post-update executed on the same thread in that mode.
Serial dispatch improved some early gaps, but the full sample still
exceeded 100 ms. One serial gap showed the main thread runnable while
the sampler itself went quiet. Another serial gap still showed a futex
wait. These observations rule out the parallel post-update barrier as
a complete explanation. [Gazebo 10.5 runner source](https://github.com/gazebosim/gz-sim/blob/gz-sim10_10.5.0/src/SimulationRunner.cc)

## Observer and validation

The opt-in `WORKSTATION_CARRY_MONITOR=physics-state` mode reads the
existing `JointPosition` entries created by the frozen Gazebo control
plugin. In one const post-update callback, it reads actual positions
for the five arm joints and six gripper joints, the active cylinder,
passive cylinders and fixtures. It also records model and joint
identities, simulation time, Gazebo iteration and monotonic capture
time. This eliminates the need for a ROS arm bracket to compute each
attachment comparison. During carry, the independent ROS arm and
clock must still be fresh. When a compatible ROS arm sample is
available, the monitor compares it with the native arm measurement.
Existing action tracking, held-gripper monitoring, actuator guard,
interlock, lift snapshot, emergency stop and memory checks remain in
force. The 100 ms freshness, 4 mm attachment error, 4 mm first lift
and 0.02 rad tracking gates apply. [Gazebo joint API](https://gazebosim.org/api/sim/10/classgz_1_1sim_1_1Joint.html) · [ROS controller source](https://github.com/ros-controls/gz_ros2_control/blob/lyrical/gz_ros2_control/src/gz_system.cpp)

All captured physics packets in the stationary comparisons contained
the full 11-joint set. The integrated captures included all nine
workstation objects. Replay admitted 1,229 consecutive stationary
comparisons on the default integrated capture, then rejected a stale
physics observation. Replay admitted 1,940 on the serial capture,
then rejected independent arm feedback after 100 ms. Attachment error
through the synchronized stationary intervals was below 0.000001 mm.
Capture-to-check p99 was 10.56 and 9.24 ms, respectively. All three
private plans succeeded in the narrow and both integrated policy
checks. The UDPv4 session also passed its three private plans.

Deliberately pausing the stationary serial scene stopped physical
observations. The pause was acknowledged at 20693.938086 s monotonic.
The pause-window replay rejected the cylinder observation at
20693.925588 s, 100.68 ms after the last observation. The independent
actuator guard subsequently latched on stale arm or projected wrench.
The paused world was shut down without resuming.

Twenty-six automated tests cover normal and delayed observations,
sequence and iteration order, stale/missing streams, pause/shutdown
semantics, arm readback disagreement and attachment displacement. The
archived narrow-platform release supplied a real Gazebo cylinder
displacement applied to a synthetic held-state replay. This was a
controlled functional check, with no live induced slip or new sorting
motion.

## Transport comparison and qualification decision

A separately reviewed test selected `FASTDDS_BUILTIN_TRANSPORTS=UDPv4`
for the fresh guarded session and both subscribers. It held the
integrated geometry, serial callback policy and controller configuration
fixed. The maximum DDS source-to-receive age fell from 172.74 ms in the
default-transport idle capture to 7.09 ms in the UDPv4 planning capture.
Their p99 values were 2.88 and 2.41 ms. This is one measured A/B comparison
under different guest load. The DDS change is experimental. [Fast DDS transport selection](https://fast-dds.docs.eprosima.com/en/stable/fastdds/env_vars/env_vars.html#fastdds-builtin-transports)

The worst UDP arm gap was already present at the publisher. Arm sample
11591 was published at realtime 1796559116.932571644 s with simulation
stamp 126.632 s. Its immediately following sample 11592 was published at
1796559117.043270334 s with simulation stamp 126.641 s, a 110.70 ms source
gap across 9 ms of simulation time. DDS receipt took 0.10 and 0.05 ms
respectively. The independent clock and direct physics feed showed the
same progression stall. Replay admitted 3,018 comparisons over 33.02 s
with peak attachment error below 0.000001 mm and a 10.09 ms p99
capture-to-check interval. At monotonic 20895.772699 s the independent
arm state was 100.34 ms old and failed the unchanged freshness gate.

The experiments validated same-iteration acquisition and reproduced
separate simulator progression and transport delays. Neither
alternative kept all mandatory inputs fresh under the measured workload.
The unresolved question is which server activity or worker owns the
long waits. The environment rejected even an unprivileged `perf stat`
context-switch probe with `perf_event_paranoid=4`. The `/proc` sampler
records the wait channel but cannot resolve the userspace stack.
There was no new guarded motion, five-object planning, sorting result or
demonstration capture. All sessions were stopped and their latches
retained. The 430 × 400 mm workstation, prior demonstrations and Batch 19
records remain available.

[Raw telemetry, summaries, replays, tests and managed-session records](synchronized-state-evidence.tar.gz)

## Reproduction

The diagnostics are read-only and require a new approved, managed
Gazebo instance for each different configuration. The saved three
private plans apply to their specific sessions only. Review the
historical latches before startup and pass their exact session IDs
using the existing guard workflow.

```bash
source /opt/ros/lyrical/setup.bash
source install/local_setup.bash
export OPENBLAS_NUM_THREADS=1
station=experiments/cylinder_sorting/2026-12-06_workstation
build=logs/workstation-pose-reader-build
cmake -S "$station/pose_reader" -B "$build" -DCMAKE_BUILD_TYPE=Release
cmake --build "$build" -j2
(cd "$station" && python3 -m unittest -v \
  test_carry_feedback test_pipeline_feedback test_lift_feedback test_physics_state)
```

Create the observer world with `prepare_feedback_world.py STOCK OUTPUT
LIBRARY SOCKET --robot robotic_arm --joint NAME ... --topic-timing`.
Use all five arm and six gripper joint names from the controlled robot
URDF. The A/B dispatch test adds `--serial-postupdate`. Gazebo startup
uses the existing guarded workstation options plus `--observer-world
OUTPUT`. Diagnostic runs used `station.py DIRECTORY` without
`--execute-plan` for private planning and the corresponding
`demo.py DIRECTORY` without `--execute` for the narrow scene. For a
fixed recording window, pass the observer socket, a fresh log path,
and the startup manifest to the collector.

```bash
python3 "$station/collect_state_sources.py" "$socket" trace.jsonl "$manifest" --seconds 90
python3 "$station/analyze_state_sources.py" trace.jsonl
python3 "$station/replay_physics_state.py" trace.jsonl "$cylinder_name"
```

Run `workstation_ros_timing NATIVE_TXT SECONDS` concurrently to capture
DDS metadata and pass `--native-ros NATIVE_TXT` when summarizing.
`sample_scheduler.py MANIFEST OUTPUT --seconds 95` records the server's
kernel wait channel. All wall-liveness decisions use monotonic clocks.
DDS source and receive timestamps share the realtime domain and are
used to locate transport latency. Simulation time is used for state
correlation and progression.
