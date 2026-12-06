# Continuous subscriber lifecycle and motion admission

This study starts the native diagnostic receiver and the production
Python feedback and clock callback classes before the managed Gazebo
startup. Both stay registered through scene staging and the complete
private planning workload. A separate pair registers late, after
planning, to test discovery on a running session while the early
receivers stay open. The native executable records matched publisher
counts. The Python executable records graph visibility and uses the
production sensor-data QoS and depth-one clock QoS. Graph visibility
and DDS matching are distinct observations. Both record publisher
sequence, source timestamp, DDS receipt timestamp and callback time.

The guest heartbeat starts before the simulator. Independent physics
and same-iteration observer capture begins after the managed startup
admits its independent actuator guard. The original startup interval
remains in the DDS and heartbeat traces. Complete advancing gaps and
time from registration to first delivery remain in the report.
Waiting for a publisher to exist is recorded explicitly. It is not an
excuse for a gap after advancing feedback becomes available.

## Transport and DDS lifecycle audit

| Boundary | Existing path | Lifecycle finding |
| --- | --- | --- |
| Managed startup | `start_sim.sh` and `sim_probe.py` | Startup probes are bounded, separate processes. The independent actuator guard and watchdog remain owned by the launcher. The diagnostics provide no motion admission. |
| Staging and preflight | `station.run`, `live_restore`, `check_staged_scene` | The scene reader is selectable and issues new independent service requests. The legacy pose check subscribes to the full Gazebo pose topic for each read. The staging preflight also creates local Python controller feedback and a separate lift-state client. |
| Private planning | `station.plan`, `check_scene` | Each candidate phase still checks MoveIt state, independent Gazebo identities and poses, active controllers, and guard and memory health. The stationary candidate uses one fresh-response scene reader and a long-lived full-pose subscriber for all repeated plan checks. |
| Saved-start return before pickup | `restart_recovery.return_prepared_to_start` | Creates an independent fresh pose check, then temporary pose and controller feedback readers if a return is needed. This is a separate communication lifecycle before the first goal. |
| Pickup and grasp | `OneCycle.__init__`, `check_pose_feed`, `cylinder_pose` | Each cycle constructs its feedback executor and a pose observer. The one-shot cylinder endpoint uses a separate subscription. Action events and live independent controller and object checks remain necessary. |
| Initial lift and carry lift | `Cycle.lift`, `LiftFeedback` | Each lift starts a separate dynamic-pose subscription and a fresh synchronous state-service subprocess. The latter is a real new Transport reply endpoint. It must remain independent of the live pose callback, and each lift still needs a fresh iteration-specific response. |
| Free-space carry | `Cycle.carry_sources`, `IsolatedTrace`, `SimulationClock` | The per-cycle Python arm executor and independent clock subscription provide inputs for bounded correlation. The same-iteration socket is bound by each observer instance. A standalone diagnostic subscriber does not keep these production objects alive. |
| Placement and occupied slots | `station.execute`, `Preview.select`, `Placement` | Fresh scene and pose comparisons enforce settled pose, correct slot, and no unexpected attachment, and actual previous slot occupancy is used for later collision and retreat checks. The shared persistent-boundary check now uses the selected scene reader once and retains both containment checks. |
| Return and final verification | `OneCycle.run`, `Cycle.respawn_next`, `station.execute` | The Gazebo statistics subscription is recreated per cycle for timings. The final fresh scene comparison and independent pose and saved-start checks still run. The live cycle has no object reset at this boundary. |

Creating a Python Gazebo node and registering a subscriber can change
callback state without necessarily creating a new ZeroMQ reply
endpoint. The transport service subprocesses are the clearest cases
of new reply endpoints. The reader used by this study keeps one
full-pose subscription and only returns a complete sample received
after the current request, with an advancing simulation stamp and
receipt no older than 100 ms. A duplicate timestamp cannot satisfy
another request, regressing stamps latch an error, and missing or
duplicate names fail closed. The independent MoveIt comparison
continues unchanged. This is a stationary candidate. The production
lift-state subprocess, carry observer ownership and per-cycle feedback
executor still need session-level lifetime changes before any claim of
persistent motion monitoring.

## Reproduction

Build the lifecycle tools from this directory with ROS Lyrical sourced.
The runner uses the installed stock Gazebo plugin and the previous
read-only phase, worker and observer builds. It verifies the explicit
set of 39 previous stopped guard records, launches only the headless
guarded stack, checks the live guard through the stationary workload,
and shuts down through the managed launcher. It issues no action goals
and executes no fault injection on live feedback topics. The persistent
pose candidate has targeted offline tests for stale, missing, delayed,
duplicate and out-of-order data. Existing carry, clock, actuator,
interlock and emergency tests also apply.

See the [verified Transport-owner evidence and selectable scene reader](../2026-12-06_scene_broadcaster_6gb/README.md).

## Results and motion hold

The launch used the previously accepted workstation and preserved the
39 reviewed pending latches. Native and production-class callbacks were
registered before the simulator launch. The matched native reader
received its first arm message about 32 ms after graph matching was
observed and its first clock message about 56 ms after matching.
The controllers started approximately 18.6 s after native receiver
initialization. The overall initialization interval is recorded in
addition to the post-discovery interval. In the already-running
late control, the native arm's registration-to-first callback was
236 ms and its clock's was 1,024 ms. The Python feedback executor can
dispatch before its setup-complete marker is written, so that marker
does not measure Python's exact subscription-registration time.

| Reader | Maximum advancing arm gap (ms) | Maximum advancing ROS clock gap (ms) | Maximum arm DDS source-to-receive (ms) |
| --- | ---: | ---: | ---: |
| Native, started before Gazebo | 333.086 | 2,225.807 | 20.313 |
| Production Python classes, started before Gazebo | 332.820 | 2,228.821 | 24.914 |
| Native, joined during an established planning session | 201.985 | 125.068 | 19.508 |
| Production Python classes, joined during an established planning session | 334.882 | 335.241 | 226.231 |

The largest early arm gap occurred during staging, long after both
receivers connected. Both received every sequence from 2717 through
2750. The first 33 of 34 consecutive publications carried simulation
time 37.743 s, followed by 38.078 s. The largest raw inter-callback
interval within that group was 13.67 ms for native and 13.54 ms for
Python. The advancing clock receiver saw 330 distinct ROS clock stamps
in the same interval, and 33 physics-observer samples arrived with a
maximum source interval of 11.97 ms. The position updates must be
treated as stale for freshness admission when their timestamps stop
advancing. Receipt continuity alone does not establish source freshness.

The tagged 3.0.9 Gazebo control plugin passes its physics simulation time
to the controller manager. In controller-manager 6.10.1, the controller
update is invoked with the manager's ROS `now()`, and the 6.9.0
trajectory controller uses its update time as the state message header.
This makes the controller manager's own ROS time source and its
`/clock` receipt-to-update path the next relevant measurement.
The healthy clock seen by an external receiver does not measure the
controller manager's local clock. The point where that local time
stopped advancing remains unmeasured.
[Gazebo control plugin](https://raw.githubusercontent.com/ros-controls/gz_ros2_control/3.0.9/gz_ros2_control/src/gz_ros2_control_plugin.cpp) · [Controller manager](https://raw.githubusercontent.com/ros-controls/ros2_control/6.10.1/controller_manager/src/controller_manager.cpp) · [Trajectory controller](https://raw.githubusercontent.com/ros-controls/ros2_controllers/6.9.0/joint_trajectory_controller/src/joint_trajectory_controller.cpp)

The late production reader also exhibited a separate delivery problem.
Its 334.882 ms arm interval went from sequence 30475 to 30483, with
226.231 ms from DDS source to receive for the recovery message.
The native and Python early receivers also saw fresh-data gaps above
100 ms during the late control. They stayed connected and showed
advancing arm gaps of 122.91 and 122.86 ms during the first complete
persistent planning set. These full-window records retain all startup
violations. They do not establish that the late participants caused
the interruptions in the other receivers.

The guard-checked physics and observer capture covered 465.68 seconds
and 333,780 physics iterations without an internal iteration or
observer sequence loss. Physics steps reached 121.63 ms and observer
source gaps reached 195.82 ms. The separate guest heartbeat recorded
a 180.14 ms interruption near the end of the capture. The guest
available-memory minimum was approximately 1,764 MiB. The sampled
interval recorded 54 pages swapped in and 1,441 pages swapped out.
These observations do not identify a host or VM scheduling cause.

The initial three-object private plan passed, as did a complete
three-object private plan set with the combined persistent readers.
For that set, individual private plans took 82.78, 85.16 and 95.33
seconds. The prior scene-reader-only comparison took 29.28, 29.01 and
31.70 seconds. The comparison changes both diagnostic workload and
pose subscription, so it does not isolate the source of the slowdown.
The additional repeat was unfinished when the 350-second diagnostic
command timed out. Rclpy shutdown prevented acknowledgment of the
outstanding **plan-only** cancellation. The runner held and performed
managed shutdown. The watchdog recorded loss of its guard heartbeat
during shutdown and the new latch remains preserved.

All 35 workstation regressions, 23 guard and profile regressions,
and five targeted persistent-pose regressions passed. Fault injections
used offline data. No live actuator goals or scene resets were used
during the planning workload. The 100 ms, 4 mm and 0.02 rad admission
and safety limits remain in force. The managed simulator is stopped
and 40 pending historical and new guard records remain. Neither
integrated qualification nor five-object planning was admitted.
The previous stock reader path remains the rollback.

- [Startup and runtime metrics](measurements.json)
- [Raw DDS and guest-heartbeat recordings](dds-lifecycle-evidence.tar.zst)
- [Physics, planning, and guard evidence](stationary-evidence.tar.zst)
- [Archive checksums](SHA256SUMS)
