# Workstation feedback pipeline bench and protected stop

Revision `3856fee` was verified and pushed before this investigation. The
station remains unqualified. Two guarded Gazebo sessions staged the same
three cylinders and completed all three private plans. Neither session
sent a sorting motion goal. Both sessions were shut down. The qualified
narrow-platform demonstration at `bdcb02b` remains available for the
presentation.

## What the earlier carry record establishes

The previous live green carry recorded 147 matched observations with a
peak attachment error of 0.04362 mm. The last accepted row used cylinder
time 428.988 s, arm state 428.997 s and ROS clock 429.005 s. Calculation ran
21.97 ms after the producer callback. The maximum recorded interval between pose
producer callbacks was 20.54 ms within those matched rows. The maximum
interval between successful checks was 84.89 ms. Arm action feedback
arrived at about 21 Hz during that carry. The historical rejection combined
producer age, readback age and simulation age under a single message.
The rejected pose and individual ages were absent from the record. The
action-end entry followed cancellation and stillness confirmation and
cannot locate the rejected sample. Exact process CPU and transport queue
residence for that failure are unknown.

The narrow-platform runner at `bdcb02b` used the full Gazebo pose stream,
a Python callback scanning the pose vector, and latest-by-arrival
comparison. Its green carry logged 211 distinct poses over 10.575 wall s
and 7.855 simulation s, about 0.743× real time. Its action message timestamps
were unavailable. The integrated runner at `3856fee` kept that callback
for general stability checks and used a separate dynamic-pose process for
aligned carry. The old full stream was observed up to 1.817 s behind the
ROS clock in the integrated live run. The larger full message and earlier
controlled interpreter stall establish a mechanism for legacy backlog.
They leave the specific cause of the isolated live expiry open. [Earlier measurements and executor comparison](CARRY_ALIGNMENT.md)

## Stationary reproduction

Both tests combined live controller and clock subscriptions, independent
guard and stillness checks, the production interpolation and URDF
forward kinematics, trace writes and the memory checks. Separate private
collision planning was active at the time of each deadline failure. The
pose callbacks used in the original runner were absent from both bench
programs.

| Measurement before expiry | Native Gazebo Transport | Physics observer |
| --- | ---: | ---: |
| Consecutive matched observations | 25 | 1,140 |
| Pairing fraction through the last matched sequence | 100% | 100% |
| Pose measurements per simulation second | 65.75 | 100.00 |
| Longest consecutive matched pose interval, simulation ms | 18.00 | 10.00 |
| Largest completed producer callback gap, wall ms | 116.13 | 21.16 |
| Time since the most recent pose at rejection, wall ms | 101.27 | 93.84 |
| Producer-to-runner delay, p50 / p95 / p99 / max ms | 0.18 / 0.98 / 1.11 / 1.11 | 0.55 / 3.63 / 5.87 / 10.29 |
| Producer-to-comparison delay, p50 / p95 / p99 / max ms | 10.13 / 15.62 / 17.80 / 17.80 | 13.35 / 18.61 / 20.99 / 25.70 |
| Largest arm interpolation bracket, simulation ms | 12.00 | 14.00 |
| Observed distinct arm snapshots per simulation second | about 68 | about 100 |
| Simulation progress relative to wall time, over matched observations | 0.870× | 0.890× |
| Peak synchronized attachment error during stationary check | <0.000001 mm | <0.000001 mm |

The first bench (`20261206T112451Z-17240`) used one native C++ subscriber
process with a 64-message high-water mark and nonblocking pipe. At
monotonic 18202.925358217 s, dynamic sequence 42 (simulation 121.094 s)
was 101.27 ms old. It had reached the parent in 0.047 ms. Arm state
was already at 121.175 s and the independent clock at 121.181 s. At
18202.940220093 s, dynamic sequence 43 arrived at the native callback.
Five subsequent frames followed within 0.91 ms, through simulation
121.184 s. The full topic had a corresponding 115.96 ms callback gap.
The burst carried 15–17 ms simulation increments, consistent with
buffered delivery to the native subscriber. The full message contained
505 entity poses and up to 30,388 bytes. The dynamic one contained 19
poses and up to 1,495 bytes. The pause precedes the Python receiver
and interpolator. The experiment does not locate it within publisher,
transport dispatch or native thread scheduling. It also leaves open
whether sharing a transport process with the larger topic contributes.

The second bench (`20261206T113143Z-18784`) bypassed the pose topics.
At monotonic 18570.618526026 s, the last verified pair (sequence 7683,
simulation 76.862 s) was **103.88 ms** old. The next cylinder pose
(sequence 7684, simulation 76.872 s) had been received in 0.125 ms.
The latest arm state was 76.870 s. It could not bracket that new pose.
The last independent clock message was 76.877 s. At rejection the
pose, arm callback and clock callback were 93.84, 94.29 and 88.24 ms
old, respectively. No evidence shows slip in the matched observations.
The stall affected all three inputs even without a pose-topic callback.
The trace ends at shutdown of the bench listener, leaving the eventual
stall duration and the contribution of Gazebo versus host scheduling
unresolved. Host CPU pressure recorded afterward was 34.23% over the
preceding ten seconds. This aggregate is not an event-level CPU or
per-process utilization measurement. The failed benchmark exited before
its original CPU and RTF summaries were written. The RTF values above
were reconstructed from the recorded pairs.

## Experimental implementation and validation

The opt-in Gazebo system copies only cylinder and fixture model poses
from physics post-update every 10 simulation ms. The stock world is
otherwise byte-for-byte identical. Each bounded local datagram carries
the physics simulation timestamp and a monotonic producer timestamp,
sequence and model identities. Dropped, reordered, stale or missing
observations stop admission or monitoring. A separate comparison thread
checks the 4 mm attachment limit using controller feedback with a
maximum 75 ms interpolation bracket and no extrapolation. The
independent ROS clock, action feedback, actuator guard, interlock,
fixture/passive-object checks and memory safeguards continue to apply.
The independently subscribed Gazebo lift endpoint and release readbacks
remain in use. The first lift still requires at least 4 mm, the endpoint
timestamp limit stays 100 ms, and arm tracking stays within 0.02 rad.

Seventeen offline tests passed. These include all archived synchronized
carry rows, stale and missing feedback, a sequence gap, out-of-order
pose data, a 5 mm attachment displacement and the lift regressions.
The bounded simulator tests never reached the live fault-injection stage
because the normal-workload gates did not complete. Automatic
approval review rejected another stationary run after the unresolved
freshness stop. Both sorting trials therefore remained unstarted.
There are no new sorting durations, placement outcomes, containment
measurements or demonstration screenshots. Earlier demonstration and
protected-stop images remain in their original records.

[Raw stationary evidence and shutdown records](feedback-pipeline-evidence.tar.gz)

## Reproducing the offline checks

```bash
source /opt/ros/lyrical/setup.bash
source install/local_setup.bash
export OPENBLAS_NUM_THREADS=1
station=experiments/cylinder_sorting/2026-12-06_workstation
cmake -S "$station/pose_reader" -B logs/workstation-pose-reader-build -DCMAKE_BUILD_TYPE=Release
cmake --build logs/workstation-pose-reader-build -j2
(cd "$station" && python3 -m unittest -v test_carry_feedback test_pipeline_feedback test_lift_feedback)
```

The bench interface is `probe_pipeline.py LAYOUT OUTPUT --seconds 60`.
Native mode uses `WORKSTATION_POSE_READER` when the reader resides outside
the default build directory. Physics mode uses a private absolute path in
`WORKSTATION_OBSERVER_SOCKET`; generate a matching SDF with
`prepare_feedback_world.py STOCK OUTPUT OBSERVER_LIBRARY SOCKET` and pass
it to `scripts/start_sim.sh --observer-world OUTPUT` with the existing
guarded workstation profile. Any restart or further qualification needs
fresh operator approval after this stop.
