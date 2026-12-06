# Simulator progression and freshness audit

The approved `2d7afbe` was verified and pushed. This investigation
kept the robot, physics engine, 1 ms simulation step, controller
settings, guard thresholds, layouts and rollback configurations
fixed. All captures were stationary. The mandatory freshness gate
still requires the independent inputs to advance.

## Clock domains and protections

| Check | Clock or input | Rejection |
| --- | --- | --- |
| Carry arm, cylinder and independent clock liveness | Monotonic time of the advancing arm or clock callback and of the cylinder producer. For a queued cylinder sample, the runner receipt and producer age are both checked. | Missing, future or older than 100 ms. |
| Carry state correspondence | Simulation timestamps of controller/physics frames and the independent ROS clock. The older pose-only monitor only interpolates a bracketing arm interval at most 75 ms wide. The shared physics sample carries its own iteration and actual arm/gripper state. | Beyond 100 ms relative to the clock or among streams, invalid order or sequence, stale verified comparison, or a missing valid bracket in pose-only mode. |
| Carry attachment | Measured cylinder pose against attached-object prediction in the corresponding robot state. | Error greater than 4 mm. |
| Lift endpoint | A 500 ms monotonic request/receive budget for the live endpoint. Gazebo state, dynamic pose and both controller/action timestamps must agree within 100 ms of simulation time. | Late response, nonadvancing or wrong timestamps, inconsistent poses, or verified first lift outside 4–6 mm. |
| Normal arm liveness and held-gripper check | Independent ROS callback receipt on the general motion monitor. | Arm feedback older than 1 s during motion. A stationary wait is possible only with fresh independent proof of stillness. The held-gripper stream also has its 1 s liveness limit. |
| Independent actuator guard | Monotonic per-topic receipt ages, reaction/stall timers and heartbeat. Tracking uses measured position error. | Missing/stale arm or wrench feedback after 1 s, invalid values, tracking above 0.02 rad, or a protected wrench or stall event. |
| Interlock and emergency confirmation | Monotonic deadlines. Gazebo's pause flag and stable simulation time confirm the pause. | Block command admission under the latch. Escalate to managed shutdown if cancellation or pause verification fails. |
| Memory | Guest available memory, process RSS and periodic monotonic sampling. | The existing memory watchdogs and runner abort conditions retained their current limits. |

A newer receive timestamp leaves the original cylinder producer age
in effect. A repeated clock stamp from a paused world leaves the last
advancing timestamp in effect. A progressing world with an absent arm stream
follows the independent arm expiry path. In the synchronized mode,
same-iteration joint and object values still require independent
live ROS clock and controller feedback. The 100 ms checks fail closed
when scheduled to run. A guest-wide suspension can also delay the
process that enforces them. None of these cases waives the general
actuator guard or the emergency pause workflow.

The original 26 offline tests and six explicitly targeted clock
tests passed, along with three phase profiler regression tests. The six clock tests cover repeated pause stamps, clock regression,
continued physics without arm feedback, advancing arm state with a
late cylinder, a recently delivered record with stale simulation
time, and the independent effort policy's exact 1 s and 0.02 rad
thresholds. The prior real Gazebo pause and guard latch remain
in the earlier evidence. [Previous pause and synchronous observer](SYNCHRONIZED_STATE.md)

## Measuring progression

The profiler records monotonic timestamps at entry to PreUpdate,
before and after Update, and at its diagnostic PostUpdate callback.
CPU time on the simulator update thread is sampled around the same
Update bracket. In the installed stock stack, the Physics plugin
advertises Update. The SceneBroadcaster and Contact plugins and the
ROS control plugin use other phases. The post-to-next-pre interval
includes any remaining PostUpdate work, synchronization, server
housekeeping and rate pacing. Subsystem attribution requires
additional caller timing. ROS control writes in PreUpdate and runs its read and controller
update in PostUpdate when the simulation-time control period elapses.
A wall-clock stall can therefore interrupt arm publications without
changing the configured controller rate. [ROS controller update source](https://github.com/ros-controls/gz_ros2_control/blob/lyrical/gz_ros2_control/src/gz_ros2_control_plugin.cpp)

The initial startup refused the profiler's anonymous plugin names.
After fixing the registration, a 120 s exploratory capture found
four steps over 100 ms. The installed Physics plugin lacks the
priority interface described by the upstream source, so both narrow markers ran before physics. The corrected campaign uses
markers at the bounds of the full Update phase. The exploratory trace
is preserved with this limitation. [Gazebo system ordering](https://gazebosim.org/api/sim/10/System_8hh_source.html)

The corrected robot-only run reproduced a 681.78 ms step. The profiler
attributed 676.50 ms to the post-to-next-pre interval and 2.46 ms to
the next physics Update, of which 2.45 ms was CPU time. Between
monotonic 22459.517243 s and 22460.137582 s, the independent Linux
scheduler sampler also posted no sample. The adjacent advancing ROS
clock stamps 153.621 s and 153.622 s were 679.74 wall ms apart. Across
the nearby 659.26 wall ms, aggregate guest CPU accounting advanced
40 ticks across four vCPUs. No swap-in or swap-out was recorded.
The gap across Gazebo, the independent sampler and the guest counters
supports a broader scheduling interruption. It leaves the Mac-side event and
exact server wait owner open.

The robot window's raw phase capture completed normally. Editing the
shell wrapper during the run caused its post-capture shell to exit
early and truncate the final native DDS text record. The analyzer
discarded that one unterminated line. The phase recorder's full
120-second result and guard remained valid.

The integrated default-DDS trace also shows a narrower stall. During
the 101.99 ms step at simulation time 80.835 s, the independent
guest timer completed 21 observations while the Gazebo server's main
thread was sampled sleeping in `futex_do_wait` from 4.74 ms into the
interval through 96.85 ms. Update took 0.83 ms. The guest timer's
longest gap over the entire window was 10.04 ms. This establishes a
Gazebo-side wait with continued guest scheduling, distinct from the
broad robot-only interruption. The futex wait channel leaves open whether a worker was slow,
descheduled or waiting for another subsystem.

## Sustained comparison

Each case ran for 120 seconds. The same frozen controls and headless
mode were used. The scene cases also ran private planning. Linux
load varied across windows. The capture files contain each complete
distribution, the slow intervals and controller/DDS timing metadata.

| Configuration | RTF | Physics Update p99 / max, ms | Longest step / ten steps, ms | Steps over 100 ms | Arm callback max, ms | DDS arm p99 / max, ms |
| --- | ---: | ---: | ---: | ---: | ---: | ---: |
| Robot only | 0.968 | 0.41 / 17.69 | 681.78 / 737.21 | 1 | 738.40 | 1.18 / 3.81 |
| Narrow platform | 0.961 | 1.08 / 4.94 | 103.62 / 114.56 | 2 | 112.14 | 1.35 / 5.86 |
| Integrated, default DDS | 0.946 | 1.29 / 4.91 | 101.99 / 117.29 | 3 | 116.31 | 1.67 / 4.75 |
| Integrated, UDPv4 | 0.941 | 1.36 / 7.26 | 101.58 / 114.01 | 3 | 112.98 | 1.64 / 5.03 |
| Integrated, state observer | 0.924 | 1.51 / 11.13 | 102.08 / 112.88 | 3 | 113.80 | 1.85 / 6.25 |

| Configuration | Gazebo CPU % of one core | Gazebo peak RSS, MiB | Main-thread runnable wait, s | Main-thread voluntary / involuntary switches |
| --- | ---: | ---: | ---: | ---: |
| Robot only | 68.86 | 196.07 | 10.06 | 229,281 / 75,948 |
| Narrow platform | 78.54 | 199.45 | 16.62 | 208,799 / 167,283 |
| Integrated, default DDS | 79.89 | 214.58 | 22.17 | 187,514 / 218,201 |
| Integrated, UDPv4 | 81.67 | 212.29 | 21.73 | 183,316 / 220,781 |
| Integrated, state observer | 83.75 | 214.41 | 24.23 | 173,786 / 227,486 |

The observed controller updates stayed near 100 per simulation second.
The default-DDS and UDPv4 integrated captures had three physics steps
over 100 ms each. Both middleware runs had similar arm delivery maxima in this
comparison, at 4.75 ms for default DDS and 5.03 ms for UDPv4.
The prior long default-DDS tail was absent here. This is a matched workload comparison,
with uncontrolled guest scheduling variability. UDPv4 remains an
experimental setting.

The observer captured 11,085 consecutive physics records with no
sequence gaps. Collection took 0.039 ms median, 0.147 ms p99 and
1.495 ms maximum. Producer-to-collector delay was 1.136 ms p99
and 6.439 ms maximum. The source itself still had a 111.44 ms gap.
That delay existed before the observer could report the next frame.

Every indexed Gazebo process-group sample showed zero Gazebo swap
usage. The guest had occasional swap-ins and no swap-out in the
matched progression captures. Paging was limited in these windows. Attribution evidence locates
the long waits outside the physics update. The raw data include
main and per-thread CPU runtime, runnable wait, context switches,
cgroup pressure and throttling, resident memory and guest paging.

## Caller attribution and qualification

The separate 120-second condition-wait capture recorded two long
`pthread_cond_wait` calls in `gz::sim::Barrier::Wait`, at 101.53
and 101.93 ms. Both caller frames returned to offset `0x13d624`
in the installed AArch64 `SimulationRunner::UpdateSystems`. The
disassembly places that return after its second barrier call.
The corresponding Gazebo source identifies it as the PostUpdate
completion barrier. The surrounding steps were 102.64 and
103.25 ms, and the independent guest timer's longest interval in
that window was 10.54 ms. This establishes the actual server
synchronization site for these two waits. The delayed worker remains
unidentified. A worker may be in a later plugin callback or may
have been descheduled. The wider robot-only interruption also
delayed processes outside Gazebo. [Gazebo PostUpdate barriers](https://github.com/gazebosim/gz-sim/blob/gz-sim10_10.5.0/src/SimulationRunner.cc)

A separate control with Gazebo shut down collected 24,000 guest
timer observations over 120 seconds. Its p99 interval was 7.12 ms
and its maximum was 9.32 ms. This sampled a quiet guest window.
The earlier concurrence of the 620 ms scheduler gap and the
robot-only stall remains evidence of a broader interruption in that run.

The 100 ms requirement failed in the controlled comparisons
regardless of geometry, middleware selection or observer presence.
All five scene-specific private planning sequences passed, including
the additional wait-profile case. No sorting or five-object planning
was admitted, and all Gazebo sessions were stopped with their prior
and new latches preserved. The wait profiler and phase markers
remain diagnostic-only. The next discriminating work is worker-level
PostUpdate timing or an exact native-host comparison. Every run used
the frozen robot, layout and motion settings on the original host
allocation.

[Progression traces, resource data, guard records and disassembly](progression-evidence.tar.zst)

## Reproduce the stationary comparisons

Use the headless managed launcher and a private Unix socket directory.
The phase profiler adds independent read-only systems to the stock
world. Its callbacks do no file I/O or reactor work. They send fixed-size
batches in a nonblocking datagram. The capture rejects a truncated
batch and the analysis reports lost simulation iterations.
The observer-on comparison additionally receives the actual arm,
gripper and object records from the same-iteration observer.

```bash
source /opt/ros/lyrical/setup.bash
source install/local_setup.bash
export OPENBLAS_NUM_THREADS=1
station=experiments/cylinder_sorting/2026-12-06_workstation
build=logs/workstation-progression-build
cmake -S "$station/pose_reader" -B "$build" -DCMAKE_BUILD_TYPE=Release
cmake --build "$build" -j2
(cd "$station" && python3 -m unittest -v test_carry_feedback test_lift_feedback \
  test_pipeline_feedback test_physics_state test_clock_semantics test_progression)
scope=$(mktemp -d /tmp/workstation-phase-XXXXXX)
stock=/opt/ros/lyrical/opt/gz_sim_vendor/share/gz/gz-sim/worlds/empty.sdf
python3 "$station/prepare_feedback_world.py" "$stock" "$scope/phase.sdf" \
  --progression "$build/libworkstation_progression.so" "$scope/phase.sock"
```

For each approved case, start a fresh session with the existing
latch-review procedure, `--no-scene --headless --robot-model realistic
--actuator-profile provisional --controller-profile gain-0.2
--performance-profile velocity-1 --observer-world "$scope/phase.sdf"`
and the required exact `--prior-stopped-guard ID` arguments.
The robot-only case begins without staging. Run the existing
`2026-12-06_presentation_multi_object/demo.py DIRECTORY` for narrow,
or `station.py DIRECTORY` for integrated, with their execution flags
absent. Begin the recorder when the journal reaches `PLAN_ONLY` so
the measurement includes the remaining collision-planning workload.

```bash
bash "$station/record_progression.sh" "$manifest" "$scope/phase.sock" "$build" "$output" 120
python3 "$station/analyze_progression.py" "$output/phases.bin" \
  --scheduler "$output/scheduler.jsonl" --native-ros "$output/ros.txt" \
  --guest-clock "$output/guest-clock.txt" > "$output/summary.json"
```

Use the active manifest in `logs/sim-processes`. For the UDP-only
comparison, export `FASTDDS_BUILTIN_TRANSPORTS=UDPv4` in the
launch, staging and recorder environments. Use the default middleware
environment for the other cases. For the observer comparison, add
`LIBRARY SOCKET --robot robotic_arm --joint NAME ...` to
`prepare_feedback_world.py` as shown in the previous report, and pass
the pose socket as the sixth recorder argument. Add
`--observer "$output/phases.poses.txt"` when analyzing the capture.

The optional condition-wait diagnostic applies
`--server-wait-profiler "$build/libworkstation_wait_profile.so"
"$scope/wait.sock"` to a separately reviewed startup. Pass the wait
socket as the seventh recorder argument and analyze with
`--waits "$output/phases.waits.txt"`. This profiles long main-thread
pthread condition waits and emits caller stacks only after waits
return. Its preload environment is limited to Gazebo. It is a
diagnostic trace with added instrumentation. The GNU/Linux sandbox
allowed a process-owned tracing smoke test. Kernel `perf` and tracefs
access remained restricted.

## Native Ubuntu and UTM comparison

The guest reports QEMU, aarch64, four exposed vCPUs, about 5.26 GiB
of usable RAM and a 4 GiB swap device. Host-side observations are
needed for the macOS run queue, QEMU host wait time, the UTM
hypervisor toggle and host contention. Check the powered-off VM in UTM
under **System** for architecture, CPU cores and memory and under
**QEMU** for hardware acceleration. On Apple Silicon the guest
architecture must be aarch64 for hardware virtualization. Record the
existing allocation and compare one setting at a time. If the Mac
has spare physical CPU capacity, a four-vCPU baseline against a
higher allocation is a scheduling experiment. Changing RAM is a
separate experiment appropriate when host or guest measurements show
memory pressure. Record macOS Activity Monitor data for QEMU CPU and
host memory pressure over the matching window. [UTM QEMU system settings](https://docs.getutm.app/settings-qemu/system/) · [UTM QEMU settings](https://docs.getutm.app/settings-qemu/qemu/)

To compare native execution, use Ubuntu 26.04 LTS (Resolute) on
aarch64 or amd64, ROS 2 Lyrical and Gazebo Jetty. The reference
software is Gazebo Sim 10.5.0, Fast DDS 3.6.2 and
`rmw_fastrtps_cpp` 9.4.10. Record package versions on both systems.
Use a version-matched repository or package snapshot when available.
Matching at least four available CPUs and retaining memory headroom
above the existing 1 GiB guard floor makes the comparison closer.
[ROS 2 Lyrical supported platforms](https://github.com/ros2/ros2_documentation/blob/rolling/source/Get-Started/Releases/lyrical/supported-platforms.rst) · [Gazebo and ROS release pairing](https://gazebosim.org/docs/latest/ros_installation/)

Transfer the reviewed repository revision and the profiling evidence
archive. Keep prior latch JSON and guard histories as evidence.
Create a new checkout and rebuild the three source packages and the
native profilers on the destination. This preserves the robot,
simulation fixtures and controller YAML definitions while producing
new binaries for the destination architecture.

```bash
source /opt/ros/lyrical/setup.bash
rosdep install --from-paths src --ignore-src -r -y --rosdistro lyrical
colcon build --symlink-install
source install/local_setup.bash
```

The launcher resolves the active controller YAML from the package
share automatically. A fresh managed session needs its own process
registry and guard admission. Generated build and install directories
and prior PID manifests are machine-specific. Run the same 120-second
bench with identical headless private planning and thresholds. Compare
the phase gap, DDS and heartbeat tables before using the destination
for any guarded sorting. The native procedure is ready for operator review.
