# Native Ubuntu workstation comparison

This guide prepares a separate Ubuntu host for the next timing comparison. The
6 GB, four-vCPU UTM guest is the historical reference. The comparison asks
whether physics, observer, DDS and controller timestamp interruptions recur on
native Linux under the same stationary load. Preparation and builds are offline
with respect to the simulator. Starting a stationary run, moving to a new
machine and qualifying motion each require the applicable operator approval.
The procedures apply only to Gazebo simulation.

## Platform and dependencies

| Component | Reference target |
| --- | --- |
| Operating system | Ubuntu 26.04 LTS Resolute. The guest reports 26.04.1 |
| Architecture | Native arm64 (aarch64) matches the guest ISA. Native amd64 is supported by the ROS distribution and is a separate comparison |
| ROS 2 | Lyrical, `ros-lyrical-ros-base` 0.13.0, rclcpp 32.0.3 |
| Gazebo | Jetty, Gazebo Sim 10.5.0, Transport 15.1.0, vendor packages 0.4.6, 0.3.5, and gz-msgs vendor 0.3.4 |
| ROS bridge | ros_gz_bridge and ros_gz_sim 3.0.10 |
| Control | gz_ros2_control 3.0.9, controller_manager / ros2_control 6.10.1, trajectory controller and joint state broadcaster 6.9.0 |
| Planning | MoveIt 2.15.2 including MoveItPy, moveit_msgs 2.7.2 |
| DDS | `rmw_fastrtps_cpp` 9.4.10 with Fast DDS 3.6.2. Use default transport settings for the reference workload |
| Toolchain | Distribution Python 3.14, GCC 15 and CMake 4.2.3 on the guest. Build the probes with the destination toolchain and its installed ROS/Gazebo headers |

Set up the official ROS apt source for the destination architecture.
The ROS Lyrical deb instructions cover the locale, Universe repository and
`ros2-apt-source` package. Use the Lyrical Gazebo vendor stack. Use a trusted
package snapshot if exact versions have left the live repository, and retain
the exact package build identifiers for each run. If only newer versions are
available, record every difference before testing and treat the comparison
as an environment-plus-versions change.
[ROS Lyrical Ubuntu deb installation](https://docs.ros.org/en/lyrical/Installation/Ubuntu-Install-Debs.html) ·
[Gazebo Jetty ROS installation](https://gazebosim.org/docs/jetty/ros_installation/)

On the destination, use the reviewed apt versions and run the following from
a clean Bash shell. Install with a native system Python. Initialize rosdep on
hosts where it has yet to be initialized.

```bash
sudo apt update
sudo apt install build-essential cmake git curl ripgrep zstd binutils   python3-numpy python3-yaml python3-pytest python3-rosdep python3-colcon-common-extensions   ros-lyrical-ros-base ros-lyrical-xacro ros-lyrical-moveit ros-lyrical-moveit-py   ros-lyrical-ros-gz ros-lyrical-gz-ros2-control ros-lyrical-ros2-control   ros-lyrical-ros2-controllers ros-lyrical-rmw-fastrtps-cpp   ros-lyrical-gz-sim-vendor ros-lyrical-gz-transport-vendor ros-lyrical-gz-msgs-vendor
sudo rosdep init
rosdep update --rosdistro lyrical

git clone git@github.com:Yashsaini25/autonomous-pick-and-place-arm.git
cd autonomous-pick-and-place-arm
# Set NATIVE_GUIDE_REF to the approved commit containing this guide.
git switch --detach "${NATIVE_GUIDE_REF:?Set the approved guide commit SHA}"
baseline=5902a92e52c35cd4198bc5bee1c7540ed6503c41
git merge-base --is-ancestor "$baseline" HEAD
git diff --exit-code "$baseline" HEAD -- src scripts
source /opt/ros/lyrical/setup.bash
rosdep check --rosdistro lyrical --from-paths src --ignore-src
```

The tracked MoveIt config declares `warehouse_ros_mongo`. It is absent from the
reference Lyrical installation and the headless workstation does not launch a
warehouse. If this key is unavailable, record the rosdep output and resolve
the remaining keys with `--skip-keys warehouse_ros_mongo` as shown below.
When available, omit the skip to install the optional backend too. Review and
resolve all other reported missing dependencies before building, and keep the
package manifests unchanged. [VM package builds](vm-packages.tsv)

```bash
rosdep install --rosdistro lyrical --from-paths src --ignore-src \
  --skip-keys warehouse_ros_mongo -y
colcon build --base-paths src --packages-select robot_arm_control \
  six_dof_robot_description six_dof_robot_moveit_config --symlink-install --executor sequential
source install/local_setup.bash
python3 -c 'import gz.transport, gz.msgs.scene_pb2, moveit.planning, numpy, rclpy, yaml'
```

The managed launcher resolves the legacy literal controller YAML path in the
canonical URDF to the installed description package. Run the managed launcher
from the rebuilt workspace. Loading the raw test URDF directly may require old
absolute paths. The meshes, profiles, planning code and reader sources are
tracked. The previous VM's `install/`, CMake caches, generated worlds, plugin
binaries and socket directories are machine-local. The old probe scripts also
reference VM-only build paths and guard IDs. Generate these inputs locally using
the new procedure. Keep the user's Gazebo server config and resource paths out
of the destination setup. Record any destination defaults or overrides before
comparison. The Gazebo system libraries remain installed and untouched.

## Keep evidence separate from the destination registry

Keep the checked-in archives, Batch 19, workstation geometry and rollback
profiles in Git. The VM's local, checksum-verified evidence bundle lives under
`logs/native-ubuntu-source-evidence-20261207/`. It contains a copy of
`boundary_checks.jsonl`, an inventory of the 41 latched stops and a compressed
copy of `logs/actuator-guard/`. Keep the original evidence on the source too.
On any authorized copy or backup, verify `sha256sum -c SHA256SUMS` and keep the
bundle outside the destination checkout's active `logs/`. The VM's modified
boundary file is a historical artifact. The destination will have its own
records.

Create an independently reviewed registry in the destination checkout's
`logs/`. Use the default location for the launcher and guard client. Start
from a reviewed stopped state with no existing managed `.tsv` manifests or
unmanaged Gazebo, MoveIt, controller, bridge or watchdog processes. Transfer
neither `logs/sim-processes/` (including its PID/start-tick and guard locator
files), nor the VM's compiled binaries, locks, live guard directories or
sockets. On subsequent destination runs, review all stops on that destination
and supply `--prior-stopped-guard ID` only for exact, independently reviewed
stopped sessions as required by the launcher. Keep all pending files and
durable latches intact. Archive destination evidence separately from the
registry.

## Build local diagnostics without starting Gazebo

```bash
base=experiments/cylinder_sorting
guide="$base/2026-12-07_native_ubuntu"
station="$base/2026-12-06_workstation"
lifecycle="$base/2026-12-06_subscriber_lifecycle"
workload="$base/2026-12-06_scene_broadcaster/stationary_workload.py"
build="$PWD/logs/native-ubuntu-build"
mkdir -p logs
scope="$(mktemp -d /tmp/workstation-native-XXXXXX)/run"
"$guide/prepare.sh" "$build" "$scope"
export WORKSTATION_POSE_READER="$build/observer/workstation_pose_reader"
export OPENBLAS_NUM_THREADS=1
export RMW_IMPLEMENTATION=rmw_fastrtps_cpp
pytest -q "$station" "$lifecycle/test_world_pose_reader.py"   "$base/2026-12-06_controller_clock/test_admission.py" "$base/2026-12-03_batch18b"
```

The helper builds the portable plugins and receivers for the current ISA. It
starts from the installed stock world, appending the same-iteration observer
with the five arm positions and six gripper/flange linkage joints from the
VM's observer configuration, plus the bounded physics phase profiler. The
default physics, parallel PostUpdate and stock SceneBroadcaster stay active.
The generated world refers to the local libraries and short Unix socket
paths. Use a new scope per session. Use normal unprivileged Linux process
statistics. The ARM64 wait profiler and controller clock interposition depend
on exact VM build IDs, symbols and offsets. Leave them out of the portable
comparison on both machines. Reproducing those traces separately on a different
binary would require a version-specific review and calibration.

Offline verification on the ARM64 guest used a clean `git archive` extraction
of the approved baseline with the guide tooling added. The three workspace
packages and both diagnostic CMake projects built successfully. Inspection
verified the generated world's stock configuration and four appended plugin
entries, the installed controller YAML in both launch descriptions and mesh
resolution. The managed launcher accepted the profiles and world in dry-run
mode. The 66 targeted offline tests passed. The destination apt/rosdep
installation, a native amd64 build and active plugin loading on a
destination host remain to be verified there.

The persistent scene reader obtains an independent fresh scene response for
each verification. The persistent pose reader obtains a new transport sample
for every requested check. It rejects reused and invalid state. Use them for
the matching planning cases below. The separately selectable same-iteration
observer has its own physics source. For the later motion procedure it supplies
the aligned carry state while the actuator guard and independent controller
feedback and ROS clock checks remain active.

## Approved matched stationary workloads

Use a dedicated destination session with no other Gazebo/ROS process from this
project. Record the same intended CPU budget and workload count on both systems.
If using native resources without constraining them, report the difference in
CPU model, topology, effective CPUs, affinity and RAM/swap alongside the Linux
kernel and package versions. Keep the UTM VM unchanged. Use an isolated ROS
domain and Gazebo partition for each run, with the same values for every
process in a run. Use the same DDS discovery range and default Fast DDS
transport settings on both sides. Clear custom DDS profiles, UDP-force
variables and preloads in the benchmark shell. Record any custom settings and
keep unrelated GUI and monitoring workloads out of the baseline.

```bash
# Choose an unused domain and a unique partition for the isolated destination.
export ROS_DOMAIN_ID=42
export GZ_PARTITION="workstation-native-$(date -u +%Y%m%dT%H%M%SZ)"
unset FASTDDS_DEFAULT_PROFILES_FILE FASTRTPS_DEFAULT_PROFILES_FILE FASTDDS_BUILTIN_TRANSPORTS
unset RMW_FASTRTPS_USE_QOS_FROM_XML LD_PRELOAD SORTING_LOG_DIR SORTING_ROS_SETUP
```

Use distinct fresh guarded sessions for the cases below. Record monotonic
event boundaries and leave the early receivers running through staging,
planning and the tail. The phase/observer collector begins when the guard
reports ready, so early DDS startup is measured while physics/observer startup
coverage before guard readiness is unavailable.

| Case | Station and planning load | Measurement |
| --- | --- | --- |
| Stock monitoring | Stage the three-object fixture; then keep monitoring active without additional planning. Report staging separately as it includes its normal private plan | At least 120 s of monitoring after staging. Report the entire run plus the marked idle interval |
| Historical workflow | Stage with the persistent scene reader and repeat the complete three-object private plan once with that reader | 355 s of guarded phase/observer capture, with DDS and heartbeat covering the whole session. Matches the clock study workload, with stock server and controller instrumentation absent |
| Preferred planning | Same staging and planning, with the persistent scene and pose readers in the repeated private plan | Keep identical capture duration and request configuration on both hosts. Use a planned longer window if necessary to cover all three private sequences plus a steady interval |
| Optional monitoring | Same preferred planning, plus a fresh scene/pose check between plan sets with a fixed review-approved interval | Match two sets and spacing in the control. Use `--repeats 2 --spacing 140 --monitor-every 15` when the first set fits the spacing. If the spacing contains no inter-plan pause, this case delivered no extra checks |

Fix the workload and thresholds before testing. For the historical vs native
comparison use the same staging order and identical guard and robot profile.
Preserve all startup samples. Counts and elapsed times, including startup,
service failures, cancellation and an incomplete work period, travel with the
result. A new VM comparison needs separate approval and a discriminating
hypothesis, such as whether removing workstation virtualization while holding
the portable measurement stack fixed removes a guest-wide interruption. The
existing VM evidence can serve as the immediate reference.

### Capture procedure

The commands assume the variables from preparation and a reviewed stopped
state. Run in one dedicated shell. Keep the active registry local and separate
from `run`. Define the exact locally reviewed historical-guard list as a Bash
array of flag/value pairs. The example has no prior stops. If any command
fails or the operator stops the trial, use the cleanup below and keep the
partial records for review. A latched stop keeps the motion gate closed.

```bash
run="logs/native-stationary-$(date -u +%Y%m%dT%H%M%SZ)"
mkdir "$run"
prior=()
seconds=355
receivers_seconds=780
mark() { python3 -c 'import time,sys; print(time.monotonic_ns(),sys.argv[1])' "$1" >> "$run/timeline.txt"; }
git rev-parse HEAD > "$run/commit.txt"
git status --porcelain > "$run/git-status.txt"
dpkg-query -W -f='${Package}\t${Version}\t${Architecture}\n' > "$run/packages.tsv"
{ uname -a; lscpu; nproc; free -b; swapon --show; cat /etc/os-release; } > "$run/host.txt"
printf 'RMW_IMPLEMENTATION=%s\nROS_DOMAIN_ID=%s\nGZ_PARTITION=%s\nROS_AUTOMATIC_DISCOVERY_RANGE=%s\n' \
  "$RMW_IMPLEMENTATION" "$ROS_DOMAIN_ID" "$GZ_PARTITION" "${ROS_AUTOMATIC_DISCOVERY_RANGE:-default}" > "$run/discovery.txt"
cp "$scope/world.sdf" "$run/world.sdf"
sha256sum "$build/observer/"*.so "$build/observer/workstation_pose_reader"   "$build/receivers/native_timing" "$build/receivers/guest_clock" > "$run/probes.sha256"
: > "$run/planning.log"
"$build/receivers/native_timing" "$run/native-early.txt" "$receivers_seconds" native_ubuntu_early &
native_pid=$!
python3 "$lifecycle/production_timing.py" "$run/production-early.txt" "$receivers_seconds" &
production_pid=$!
"$build/receivers/guest_clock" "$run/guest-clock.txt" "$receivers_seconds" &
guest_pid=$!
```

Before advancing, verify that both event files contain `registered` and that all
three collectors are alive. Registration is distinct from first DDS receipt.
Use the managed launcher only after the destination review. In every example,
advance to the next command only when the preceding check succeeds.

```bash
rg -q registered "$run/native-early.txt.events"
rg -q registered "$run/production-early.events"
kill -0 "$native_pid" "$production_pid" "$guest_pid"
mark simulator_start
scripts/start_sim.sh --no-scene --headless --robot-model realistic   --actuator-profile provisional --controller-profile gain-0.2   --performance-profile velocity-1 --observer-world "$scope/world.sdf"   "${prior[@]}" > "$run/startup.log" 2>&1
mark guard_ready
shopt -s nullglob
manifests=(logs/sim-processes/*.tsv)
test "${#manifests[@]}" -eq 1
manifest=${manifests[0]}
guard=$(cat "${manifest%.tsv}.guard")
test ! -e "$guard/fault_pending"
cp "$manifest" "$run/manifest-evidence.tsv"
python3 "$lifecycle/collect_phases.py" "$manifest" "$scope" "$run" "$seconds"   --without-wait-trace &
phases_pid=$!
```

Verify that `$scope/phase.sock` and `$scope/poses.sock` exist and the collector is
still alive. Run staging and the matched workload using the same guard.
Staging creates the fixture and cylinders and performs private planning. The
arm remains stationary. Use a separate output folder for a separately approved
inventory probe (`python3 "$workload" inventory`); inventory creates a fresh
endpoint and three service requests, adding load. In the monitoring-only
case, skip the second planning command, record the start/end of the idle
interval and require at least 120 seconds of post-staging capture. In the
historical workflow omit the pose reader flag from the second command.

```bash
mark stage_start
python3 "$station/station.py" "$run/stage" --persistent-scene-reader > "$run/stage.log" 2>&1
mark stage_done
test ! -e "$guard/fault_pending"
mark planning_start
python3 "$workload" plan "$run/stage" "$run/planning"   --persistent-scene-reader --persistent-pose-reader > "$run/planning.log" 2>&1
mark planning_done
test ! -e "$guard/fault_pending"
kill -0 "$native_pid" "$production_pid" "$guest_pid" "$phases_pid"
wait "$phases_pid"
mark capture_complete
```

If the phase window expires before planning and the requested idle tail finish,
retain the run as incomplete. Use the built-in planning deadlines and shutdown
procedure. Forcing an outer process timeout can shut the ROS context down
before cancellation is acknowledged. Compare source times and independent
receipt times, full-run and startup/steady-state windows, plus all dropped,
duplicate, delayed, stale and consecutive-source sequence gaps. Use a late
receiver control only as a separately marked case while the early pair remains
active. The native receiver takes `OUTPUT SECONDS NODE_NAME` and the production
receiver takes `OUTPUT SECONDS`; use a fresh `native-late.txt` and
`production-late.txt` with explicit start/end markers.

### Cleanup and evidence review

```bash
mark capture_stop_requested
scripts/stop_sim.sh > "$run/shutdown.log" 2>&1
kill -INT "$native_pid" "$production_pid" 2>/dev/null || true
kill -TERM "$guest_pid" 2>/dev/null || true
wait "$native_pid" "$production_pid" "$guest_pid" 2>/dev/null || true
# Use the actual destination guard path recorded by the active manifest.
cp -a "$guard" "$run/guard-evidence"
python3 "$lifecycle/analyze.py" "$run" > "$run/measurements.json"
```

When exiting early, also account for the phase collector and any planning
process using the normal cancellation/shutdown path. Verify processes and owned
manifest state after shutdown. Preserve the manifest copy as historical evidence,
outside the active registry, and copy managed launcher logs for the session
from `logs/` into the evidence folder. Keep raw planning outputs and guard
records even on failure. Inventory and checksum an archived evidence copy
before moving it off the destination.

Compare phase simulation iteration continuity and progression gap, observer
source progression and receive gap, controller header progression and DDS
source/arrival gaps, independent ROS clock, guest heartbeat, process
scheduling, RSS, memory pressure, swap-in/out, scene-service latency and each
private plan's elapsed time/result. Use maxima, percentiles, counts over
100 ms, elapsed coverage and explicit loss diagnostics. The guard's verdict
and preserved raw time bases take precedence over a summary percentile.
Report the physics phase/scheduler start boundary and use the native and
production receiver timelines to compare subscriber startup. The portable
profile locates progression gaps. Direct SceneBroadcaster/Transport attribution
still requires separate instrumentation. The corrected persistent reader
remains the preferred candidate, with the original paths still available for
rollback.

The VM controller-clock run recorded maxima of 102.54 ms in physics,
118.99 ms in same-iteration observation, 123.19 ms in native arm advancement,
122.28 ms in production-class arm advancement, 2,145.22 ms in the native ROS
clock stream and 22.77 ms in the guest heartbeat. Compare the corresponding
metrics and raw window boundaries, allowing for differences in the probe
stack. The previously observed 226 ms DDS delivery delay and 180 ms guest
heartbeat interruption are separate observations. The latest controller clock
lag of up to 8 ms did not explain the earlier 333 ms repeated-timestamp
event. Its cause remains open. Leave the system controller code and
upstream PR #3684 unchanged.
[VM controller-clock record](../2026-12-06_controller_clock/README.md) ·
[6 GB SceneBroadcaster record](../2026-12-06_scene_broadcaster_6gb/README.md) ·
[Subscriber lifecycle record](../2026-12-06_subscriber_lifecycle/README.md)

## Conditional qualification

A native startup or a short stationary pass alone gives no motion admission.
Review sustained representative results, the full startup interval, the fault
bench and all target-specific admission gates before requesting authorization.
Use the targeted offline tests above and the reviewed fault bench for delayed, missing, stale,
out-of-order or repeated feedback, clock regression, simulator stalls and
cancellation. Review paused/stalled execution handling in the approved bench
before any motion qualification. Require fresh, advancing state across
production monitors and independent sources. Preserve the 100 ms freshness
limit, 4 mm attachment limit, 0.02 rad tracking limit, emergency pause and
shutdown, actuator guard, interlock and memory protection from startup. Keep
robot configuration, gains, physics, limits and motion profiles unchanged.
[Observer and fault evidence](../2026-12-06_workstation/SYNCHRONIZED_STATE.md) ·
[Read-only stationary fault probe](../2026-12-06_workstation/CARRY_ALIGNMENT.md)

For separately authorized qualification, prepare a new scope and new managed
session with the same observer world/profile options. Export
`WORKSTATION_OBSERVER_SOCKET="$scope/poses.sock"` and
`WORKSTATION_CARRY_MONITOR=physics-state`. The production carry observer must
own the pose socket; the passive phase collector used for the benchmark
cannot bind it at the same time. Follow the reviewed synchronized-state
configuration. Stage the three-cylinder layout with
`python3 "$station/station.py" "$three" --persistent-scene-reader`, where
`three` is a new directory under the destination `logs/`. Inspect
`PLAN_ONLY_PASSED`, `planning.json`, the verified scene identities and guard
health before seeking motion admission in that same session. Once approved,
run `python3 "$station/station.py" "$three" --execute-plan --persistent-scene-reader`.
Preserve the physical attachment, release, settled slot poses, tracking and
return-to-start records and cycle times. Require complete protocol verification
for all three objects. Capture before/after images while the arm is still if
approved and close the GUI before any motion.

Only after complete three-object success, prepare a fresh independently
reviewed guarded session. Run
`python3 "$station/station.py" "$five" --count 5 --persistent-scene-reader`
with a new destination directory. Review every pickup, occupied-slot placement,
collision clearance and retreat/return against predicted drops, including the
previously sorted cylinders. Require fresh settled-state and occupied-slot
verification during the actual run. With admission and execution authorization,
run `python3 "$station/station.py" "$five" --count 5 --execute-plan --qualified-three "$three" --persistent-scene-reader`.
Review the recorded one-attempt claim. Throughout each continuous demonstration,
keep the original staged scene and verify fresh independent state without
scene resets, teleportation or manual repositioning. If a gate fails, record
the specific failure and preserve the stopped state before considering another
attempt.
[Integrated workstation procedure and rollback references](../2026-12-06_workstation/README.md)
