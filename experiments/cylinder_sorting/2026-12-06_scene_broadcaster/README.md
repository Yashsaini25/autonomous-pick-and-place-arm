# SceneBroadcaster stall investigation

The [5 GB comparison](../2026-12-06_workstation_memory_5gb/README.md)
recorded five 99.92–106.50 ms completion-barrier waits with the
SceneBroadcaster worker last and at most 0.118 ms of worker CPU per call.
The integrated configurations still breached 100 ms. Guest paging
increased in the matched default-DDS window. The broader interruption
in the separate worker trace remains a distinct observation.

The operator's short macOS `vm_stat` capture comprised ten approximately
one-second intervals. Excluding its initial cumulative row, it had zero
new swap-outs, approximately 32 MiB of swap-ins, 1,218 MiB of equivalent
uncompressed pages compressed and 1,842 MiB decompressed. It had no
timestamp alignment to individual Gazebo stalls, so it cannot establish
attribution to host memory management.

Archived scheduler samples with per-thread detail nominally bracket
four of the five waits. Over brackets of approximately 0.5–1.0 s,
TID 8807's reported Linux runnable-delay increments were 52.88, 26.71,
68.87 and 59.63 ms for iterations 42767, 120546, 91036 and 43101,
respectively. Iteration 42391 lacks a preceding detailed sample.
These are cumulative counters over coarse intervals that also include
unrelated work. The sample timestamps precede the individual procfs
reads. The counters neither resolve the worker's state throughout each
wait nor capture all possible host vCPU interruptions.

## Version-matched source and binary

The installed ROS vendors are `ros-lyrical-gz-sim-vendor`
`0.4.6-1resolute.20260929.224954` and
`ros-lyrical-gz-transport-vendor` `0.3.5-1resolute.20260914.181523`.
Their release recipes default to tags `gz-sim10_10.5.0` and
`gz-transport15_15.1.0`, respectively. The installed SceneBroadcaster
ARM64 build ID is `8bdcef2fdcc3d313e4dd32a267b0c5b1d8428992`.
The installed Transport build ID is
`cbf9503d84c3f4a21f69fb1592bab6129cc9e56f`. The binary disassembly
confirms the mutex acquisition in `Publisher::HasConnections` and the
100 ms service connection calls described below. The build verifies both
upstream SceneBroadcaster file hashes and requires exact Sim and Transport
versions. [Sim vendor recipe](https://raw.githubusercontent.com/ros2-gbp/gz_sim_vendor-release/release/lyrical/gz_sim_vendor/0.4.6-1/CMakeLists.txt) · [Transport vendor recipe](https://raw.githubusercontent.com/ros2-gbp/gz_transport_vendor-release/release/lyrical/gz_transport_vendor/0.3.5-1/CMakeLists.txt)

- SceneBroadcaster checks dynamic and full pose publisher connections
  before building pose messages, checks again inside pose preparation, and
  checks state connections on each iteration. Transport's
  `Publisher::HasConnections` acquires the recursive `NodeShared::mutex`.
  `Publish` also checks subscribers, sizes the protobuf, serializes for
  raw or remote subscribers, enqueues local callbacks and can send remotely
  on the publishing thread. The probe distinguishes these outer publish
  calls from ECM state serialization. [SceneBroadcaster](https://raw.githubusercontent.com/gazebosim/gz-sim/gz-sim10_10.5.0/src/systems/scene_broadcaster/SceneBroadcaster.cc) · [Publisher implementation](https://raw.githubusercontent.com/gazebosim/gz-transport/gz-transport15_15.1.0/src/Node.cc)
- The update worker takes `graphMutex` during entity removal on each
  iteration and during graph insertion when entities are added.
  `scene/info` assembles and copies scene data under the same mutex.
  `scene/graph` formats the graph under it. The update worker can also
  hold `stateMutex` while building full, changed or periodic state,
  notifying synchronous waiters, issuing asynchronous replies or publishing
  state. The synchronous callback's five-second condition-variable wait
  releases `stateMutex` while waiting and reacquires it before copying state.
  Service spans include both wait and processing. [SceneBroadcaster source](https://raw.githubusercontent.com/gazebosim/gz-sim/gz-sim10_10.5.0/src/systems/scene_broadcaster/SceneBroadcaster.cc)
- On the ZeroMQ path, transport receives a service request under
  `NodeShared::mutex`, runs the callback after releasing it, then
  reacquires it. For a new reply endpoint, it connects and sleeps for
  100 ms with that mutex held. `SendPendingRemoteReqs` and
  `OnNewSrvConnection` have separate new-endpoint sleeps under the same
  mutex. This gives multiple specific hypotheses for a stalled
  connection check. A fast `scene/info` callback can be followed by a
  slow transport reply. Elapsed time alone cannot identify which path
  ran or whether a worker was descheduled. [Transport threading and service dispatch](https://raw.githubusercontent.com/gazebosim/gz-transport/gz-transport15_15.1.0/src/NodeShared.cc)

The managed startup and status probes call `scene/info` from separate
Python processes. They can create new transport endpoints. Runtime
reconciliation also uses scene information for independent existence and
absence checks. The collector's pose subscriptions, normal monitoring
traffic, and private planning need their own measured windows. Service
list discovery, payload requests, and ordinary ROS planning calls have
different paths. The historical worker archive does not contain
request-level or mutex-owner timestamps.

## Offline build and capture

Use the two unmodified files from
`gazebosim/gz-sim@gz-sim10_10.5.0/src/systems/scene_broadcaster`
in a source directory outside the repository. Build the standalone plugin
against the installed vendors.

```bash
study=experiments/cylinder_sorting/2026-12-06_scene_broadcaster
cmake -S "$study" -B /tmp/workstation-scene-build \
  -DGZ_SCENE_SOURCE=/tmp/workstation-scene-source \
  -DCMAKE_PREFIX_PATH=/opt/ros/lyrical -DCMAKE_BUILD_TYPE=RelWithDebInfo
cmake --build /tmp/workstation-scene-build --parallel 1
```

After approval, use a copy of the same observer world through the existing
guarded launcher. In both the copied world and a private copy of the active server config,
replace the existing SceneBroadcaster filename with the same absolute
path to `libworkstation_scene_trace.so`. Point
`GZ_SIM_SERVER_CONFIG_PATH` at the private config. Gazebo deduplicates
plugins by filename, so changing the world alone can load a second
broadcast system. Keep the plugin name and settings. Confirm that the
owned server maps the instrumented plugin without the stock library and
that the worker profiler sees exactly one SceneBroadcaster. Retain the
existing heartbeat collector and verify the expected topics and services.
The original world and server config restore stock loading.
[Validated launcher and 6 GB results](../2026-12-06_scene_broadcaster_6gb/README.md)

Start `collect.py SOCKET OUTPUT --seconds SECONDS` in a private capture
directory before startup and set `WORKSTATION_SCENE_TRACE_SOCKET` to that
absolute socket path in the launch environment. Each datagram has
`scene sequence pid tid iteration start_ns stop_ns thread_cpu_ns lock_address operation`.
Clocks are Linux monotonic and thread CPU. Regular spans emit at 5 ms and
service envelopes emit even when fast. Traffic is nonblocking and capped
at 4,096 attempted rows. Check sequence gaps, missing coverage and
collector startup errors. A service envelope is a callback interval,
and a synchronous state service can release its mutex inside it. The
source probes preserve existing locks and all transport operations.

When kernel tracing is authorized, run `transport_probes.sh SERVER_PID 120`
for a short confirmation. It checks the mapped ARM64 library and exact
build ID, then traces three service connection sleeps and the publisher
mutex acquisition. Output carries monotonic interval, TID and mutex
address. A slow worker connection check should overlap an owner span for
the same address and acquire the mutex after that owner leaves the sleep.
Treat close timing as correlation until the mutex address and worker
identity match. Use a separate scoped scheduler capture with
`sched_switch` and wakeup events to distinguish a non-runnable wait from
time runnable off-CPU. Guest heartbeat, available memory, paging and
several guest processes' timing remain independent evidence. Tracefs
access was denied in the offline environment. The kernel probes remain
unvalidated on a live process.

## Stationary comparisons after approval

1. Recheck six-GB allocation, four CPUs, the stopped guard inventory and
   process ownership. Start only under the existing guarded procedure.
   Compare the original build with the instrumented build using matched
   120-second stationary workloads to quantify tracing overhead.
2. Keep the accepted integrated geometry and required verification. In
   stationary windows compare required monitoring only, representative
   private planning, and planning plus the normal optional monitoring.
   Timestamp each workload and request. For the narrow causal test,
   `scene_requests.py` can repeat the same read-only query sequentially
   over a persistent endpoint or from one new process per query. A second
   bounded client tests overlap separately. Use equal request counts and
   spacing and mark the first request of each client. Do not mix these
   cases into a single workload.
3. If endpoint churn is confirmed, compare reusing a persistent process
   for repeated readbacks, then scheduling optional requests so they do
   not overlap. Each required verification still gets a fresh response
   and an independent observation. If graph contention is confirmed,
   compare removal-path lock work and service hold intervals before
   considering a change to graph locking or snapshot construction.
   If publication is confirmed, compare the positive
   `state_hertz` and `dynamic_pose_hertz` options separately after
   inventorying subscribers. Their defaults are 60 Hz and full
   `pose/info` is hardcoded at 60 Hz. The state change events and service
   requests bypass the ordinary state period. Dynamic pose throttling
   does not remove connection checks. If the transport lock is confirmed,
   consider an isolated transport revision only after verifying socket
   synchronization and first-reply delivery in a stationary comparison.
4. Repeat the selected change under sustained representative monitoring.
   Compare identified SceneBroadcaster stalls and all freshness gaps,
   including broader guest interruptions. Keep the 100 ms freshness,
   4 mm attachment and 0.02 rad tracking limits plus actuator guard,
   independent clocks, emergency pause, interlock and memory protections.
   Three-object qualification remains conditional on the required checks
   and approvals. Five-object planning and qualification follow a
   successful three-object result.

If interruptions are primarily external or the VM correction proves
impractical, use the [native Ubuntu comparison](../2026-12-06_workstation/PROGRESSION.md#native-ubuntu-and-utm-comparison)
with the same geometry, diagnostics and thresholds. The ARM64 Transport
probe addresses require fresh verification for any different binary.
No migration or live Gazebo session was started in this investigation.
