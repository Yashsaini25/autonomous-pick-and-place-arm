# Controller clock and state timestamp tracing

This study uses the installed controller-manager 6.10.1,
joint-trajectory-controller 6.9.0, gz_ros2_control 3.0.9 and rclcpp
32.0.3 versions. The launcher checks the installed ELF build IDs and
uses a local observation-only preload. The existing world, its stock
SceneBroadcaster and installed packages remain in use. The diagnostic
server records:

- Return from the actual controller-manager read and entry to its
  update, with Gazebo simulation time and period from the plugin.
- Actual reads of the controller manager's own RCL clock.
- Applications of ROS time overrides to that exact clock handle,
  together with matching `/clock` takes on the same callback thread.
- Time and period passed to the arm trajectory controller and the
  timestamp and feedback-vector fingerprints at its RCL publication.
- Native and production-class DDS source, receive and callback times
  in separate always-open subscriptions. The same-iteration observer,
  actuator guard, physics timing and independent guest heartbeat also
  remain active.

The internal probe starts observing applied ROS clock messages once the
manager's clock handle has been identified at its first hardware read.
A take is attributed to that clock only when the stamp matches an
application on the same thread. The trace records the resulting QoS
rather than borrowing it from the external diagnostic subscriber.
Batched nonblocking packets cap logging overhead and allow detection
of missing records. This procedure does not change the timestamps or
timestamps used by guards. It sends no robot goals.

## Source path and correction review

The installed gz_ros2_control call sites invoke controller-manager read
and update with a `RCL_ROS_TIME` derived from the current Gazebo
iteration. Controller-manager 6.10.1 computes the controller period
using its trigger clock and invokes `trigger_update` with
`this->now()`. The installed AArch64 instructions show the
`Node::now()` call immediately before the `trigger_update` call.
The trajectory controller stamps its state message with the time
argument received by its update path. A controller-state timestamp
can therefore repeat if the manager's local ROS clock holds the same
value while Gazebo continues reading the model and invoking updates.
[Gazebo control source](https://raw.githubusercontent.com/ros-controls/gz_ros2_control/3.0.9/gz_ros2_control/src/gz_ros2_control_plugin.cpp) · [Controller-manager source](https://raw.githubusercontent.com/ros-controls/ros2_control/6.10.1/controller_manager/src/controller_manager.cpp) · [Trajectory controller source](https://raw.githubusercontent.com/ros-controls/ros2_controllers/6.9.0/joint_trajectory_controller/src/joint_trajectory_controller.cpp)

The upstream issue describes the same simulator integration mismatch.
The proposed change forwards the simulation step's acquisition time
and derives the controller period consistently from it. That design
preserves the meaning of the state timestamp. The PR was still open
when reviewed and would also change controller update timing
semantics. The installed implementation has no supported switch
identified here for selecting that behavior. The probe applies no
correction. An upstream-reviewed release or a separately reviewed,
isolated validation would need to cover zero-time startup,
controller rates, stale bridge time, and the unchanged independent
guard and clock criteria before any qualification.
[Upstream issue #3683](https://github.com/ros-controls/ros2_control/issues/3683) · [Upstream PR #3684](https://github.com/ros-controls/ros2_control/pull/3684)

## Planning cancellation and interlock review

The previous study's extra repeat was a plan-only MoveGroup action.
The outer process timeout reached rclpy context shutdown before the
result and cancellation acknowledgement. The planning client only
returns completed responses, rejects any executed trajectory in a
plan-only result, and preserves a hard failure when cancellation is
unacknowledged. It destroys its action client even on that path.
The managed launcher then stopped the owned process groups and
removed the current manifest. The watchdog latch appeared during
shutdown and remains preserved. This verifies the shutdown and
admission outcome. The pending plan did not have a confirmed action
cancellation.

The independent admission lock checks the active guard and heartbeat
inside the locked goal submission window. It rejects a pending fault,
stale guard, wrong process identity or missing active manifest. The
watchdog verifies pause or falls back to managed shutdown when it
cannot verify a safe stop. Tests exercise a context shutdown with an
unacknowledged plan cancellation, repeated arm headers with fresh
receipts, and a stalled clock and pose stream. Live fault injection
was outside this observational capture.

## Measured results

The restored guest reported 5,386 MiB usable RAM and four online CPUs.
The guarded capture ran for 355.01 seconds from managed guard readiness.
It included the integrated stationary stage, a second complete
three-object private plan set with the persistent independent scene
reader, and a separate 30-second late-subscriber observation. The early
native and production-class readers and heartbeat were already running
before Gazebo started. The physics and observer recorder remained
continuous after guard readiness.

The manager reported `use_sim_time=true`, an active ROS clock, and
the dedicated clock-thread option enabled. In this process the
matched `/clock` subscription used keep-last depth one, best-effort
reliability and volatile durability. The callback thread was TID
15666, separate from the controller update worker. The time from a
matching RCL take to its observed clock application had a 4.42 µs
p99 and a 3.36 ms maximum. This measures taken samples. It cannot
locate a delay before a take of a lost sample.

- **All 33,304 traced arm controller updates used the most recent
  recorded value of the manager's local clock.** On 20,961 updates
  this equalled the Gazebo time supplied to the manager. On the
  remaining 12,343 it lagged Gazebo, by as much as 8 ms. All 33,296
  observed arm-publication headers appeared in the controller-update
  trace.
- The historical 333 ms run of equal controller-state timestamps
  did not recur. The longest local clock application gap was
  104.878 ms with zero completed hardware reads or arm updates
  between its endpoints and one external native clock callback.
  This capture located the timestamp data path and directly measured
  the manager's clock. It did not observe which delivery or execution
  step stalled that clock during the earlier 333 ms event.
- The prior event's consecutive DDS publications establish that
  the stale stamp was present before either subscriber callback.
  Those records do not contain controller feedback vectors or
  hardware-read traces. They cannot tell whether the prior
  controller measurements were stale or whether fresh values shared
  stale metadata. The new trace fingerprints the actual outgoing
  feedback and observes completed reads to make that distinction
  on a recurrence.
- The 21 detectable missing binary records were all in the final
  107 ms, around recorder shutdown, with zero duplicate records.
  No earlier sequence gap was detected. An incomplete final
  thread-local batch can be absent even after the last observed
  sequence. Physics recorded 308,040 iterations and the observer
  had zero internal sequence losses.

| Freshness measurement | Maximum |
| --- | ---: |
| Gazebo physics step after guard readiness | 102.54 ms |
| Same-iteration observer source interval | 118.99 ms |
| Native arm advancing callback, full capture | 123.19 ms |
| Production-class arm advancing callback, full capture | 122.28 ms |
| Native external ROS clock, full capture | 2,145.22 ms |
| Independent guest heartbeat, full capture | 22.77 ms |

During the second complete private planning set the native arm
advance gap was at most 64.04 ms and the production-class arm at
most 65.23 ms. The late readers' advancing arm gaps stayed below
44 ms in this run. These intervals remain distinct from the full
startup and staging results and do not change the admission
criteria. Guest available memory remained at least approximately
1,835 MiB during the guarded capture, with 11 pages swapped in and
three pages swapped out. Both three-object private plan sets passed.

## Separate delivery and heartbeat observations

For the prior delayed arm message at DDS publication sequence 30483,
all four receivers recorded the same publisher source timestamp
and simulation stamp. The early native, early Python and late
native receivers had source-to-receive times between
0.039 and 0.465 ms. The late Python receiver had 226.231 ms
from source to receive and 0.554 ms from receive to callback.
This localizes the measured delay to that receiver's delivery
path before its Python callback. A second late-subscriber comparison
did not reproduce that magnitude.

The earlier 180.145 ms guest heartbeat interruption contained 20
recorded physics steps, with a largest step of 75.263 ms in the
heartbeat interval. The heartbeat thread consumed 46.39 ms CPU
between the recorded beats. These observations establish interruption
of the heartbeat probe and continuing simulator activity. A guest-wide
or host scheduler cause is unresolved. The prepared native Ubuntu
comparison remains available with the same geometry and thresholds.

## Admission and evidence

All 66 offline workstation, guard, pose-reader and targeted clock and
cancellation tests passed. The unchanged 100 ms freshness,
4 mm attachment and 0.02 rad tracking limits and existing actuator,
clock, interlock, emergency pause, shutdown and memory protections
remain in force. The full capture failed freshness and motion remains
held. No three-object qualification, five-object plan or native
migration began. All managed processes stopped and the 41 pending guard
records were preserved. The persistent independent scene and pose
readers and original rollback paths remain available.

- [Direct controller-clock metrics](controller-metrics.json)
- [Independent receiver, physics and heartbeat metrics](lifecycle-metrics.json)
- [Prior DDS and heartbeat cross-check](historical-correlation.json)
- [Controller clock and DDS raw evidence](controller-clock-evidence.tar.zst)
- [Guarded planning and observer raw evidence](guarded-planning-evidence.tar.zst)
- [Evidence checksums](SHA256SUMS)
