# SceneBroadcaster and Gazebo Transport at 6 GB

The guest reported 5,515,948 KiB usable RAM, four online CPUs, and
4,194,300 KiB of swap. The 36 pending guard IDs matched the preceding
reviewed set and all had durable latch records. The approved reboot-hold
and offline study commits reached `origin/main`. All runs in this study
use managed headless Gazebo with MoveIt trajectory execution disabled,
the existing workstation geometry and the frozen controller, actuator,
and physics settings.

## Attribution

On the single-broadcaster rerun, worker TID 9682 attempted
`Publisher::HasConnections` at monotonic time 3623799272997 ns.
It acquired mutex `0xb0e0bf90cb90` 100.062 ms later, spending only
0.0478 ms of thread CPU. Transport service receive TID 9542 held the
same mutex during a 100.071 ms new-reply-endpoint sleep. The two
intervals overlapped by 99.856 ms and the worker acquired the mutex
after the sleep ended. The inner operation was
`dynamic_pose_connections`, within SceneBroadcaster PostUpdate
iteration 29173. This observed wait was mutex contention. The
hypothesis does not account for other waits without a corresponding
mutex-owner interval. Guest heartbeat and scheduler measurements are
independent of that attribution.

The trace uses a version- and build-ID-checked user-space preload for
the reply and lock paths. It passes calls to the original implementations
and logs monotonic time, CPU time, TID and native mutex identity. It does
not require kernel tracing or alter the lock or sleep. This path is
specific to the verified ARM64 binary. See the earlier
[source inspection and probe plan](../2026-12-06_scene_broadcaster/README.md).

The first isolation attempt changed only the world SDF. The vendor's
server configuration independently loaded the stock SceneBroadcaster
because its filename differed. The outer worker trace exposed two
instances. That run was stopped and is retained as an engineering record.
Its timings are excluded from the matched comparison. The rerun used
matching overlay filenames in a copied world and a copied server config,
verified the stock library was absent from the server maps, and checked
for exactly one SceneBroadcaster worker before starting the study.
[Gazebo server plugin loading](https://gazebosim.org/api/sim/10/server_config.html)

## Controlled workloads

The paired monitoring-only windows ran for 120 seconds each. The
stock SceneBroadcaster worker had a median sampled callback duration of
4.21 µs across 113 coverage points. The single isolated build and
Transport trace had a median of 9.04 µs across 112. This is approximately
4.83 µs of measured additional median callback time under the matched
load. The outer worker profiler was present in both configurations.
The unchanged 100 ms freshness requirement can still be exceeded in
new-endpoint workloads, independently of this median overhead.

The planning-only cohort produced two same-mutex overlaps. Planning
with six successful station-aware status reads produced fourteen.
All three private plans passed in both cohorts. The preflight used
the same staged geometry and independent Gazebo pose and MoveIt checks.
The legacy single-cylinder status command was unsuitable for the
integrated station, so the valid rerun used the existing integrated
geometry and controller verification in its optional status workload.

Six read-only scene requests at approximately ten-second spacing each
were compared in standalone windows. The first request with a persistent
client took 250.68 ms and produced the only same-mutex overlap in
that window. Its five warm requests took 36.42–51.54 ms.
The equivalent six new-client requests took 233.45–239.91 ms,
triggered six server reply sleeps and produced five measured
publisher-lock overlaps. Request latency includes requester-side
Transport work. A server sleep does not necessarily stall the
PostUpdate worker for the whole interval if they start at different
points in a simulation step.

The bounded overlap cohort started the same six fresh requests in
three pairs at 20-second spacing between pairs. All six replies
succeeded. The server ran six connection sleeps, and three publisher
lock waits overlapped a sleeping owner. The longest physics step
reached 203.31 ms and the longest observer source gap reached 214.36 ms.
This workload shows that concurrent fresh endpoints can compound
delay even when the independent guest heartbeat remains responsive
(10.25 ms maximum).

## Persistent readback validation and admission

The correction reuses a separate scene-readback process with one
Gazebo Transport node. Each call requests the live scene and validates
the response for that request. Requests are serialized. Timeout,
malformed replies, and missing or duplicate required model names fail
closed. The existing MoveIt, Gazebo pose, controller, actuator, and
memory checks stay in the path. The integrated station exposes the
selectable `--persistent-scene-reader` flag. Qualification through
that flag was held. The selected stationary method also schedules
optional scene checks between private plans.

The first independent readback opened the endpoint before the timed
windows and took 339.95 ms. The 12 warm independent scene reads
took 30.41–72.32 ms (median 48.77 ms). In three 120-second monitored
windows the same reader completed all three plans on each repeat.
Private three-plan sequence times were 90.74, 96.84, and 94.30 seconds.
The comparable fresh-client sequence took about 94.80 seconds.
The repeat runner peaked at 204.39 MiB RSS and available guest RAM
stayed above 2,221 MiB. The guest recorded seven page-ins and zero
page-outs across the three corrected windows.

| Corrected window | Max measured SceneBroadcaster callback (ms) | Physics step max (ms) | Arm gap max (ms) | Arm gap after first 3 s (ms) | Observer source gap max (ms) | Guest heartbeat max (ms) |
| --- | ---: | ---: | ---: | ---: | ---: | ---: |
| 1 | 0.051 | 10.47 | 336.16 | 42.54 | 42.44 | 9.26 |
| 2 | 0.033 | 35.22 | 339.95 | 80.84 | 83.27 | 32.06 |
| 3 | 0.046 | 45.86 | 337.09 | 89.30 | 87.31 | 26.06 |

All three corrected windows recorded zero Transport reply sleeps and
zero same-mutex waits. All expected periodic spans arrived. Callback
maxima in the table come from periodic samples plus every recorded
callback of at least 5 ms. The valid single-broadcaster run collected
854,070 physics iterations and 85,398 observer records with no
internal losses, and 833 of 833 periodic broadcaster spans. Both
span streams had contiguous sequence numbers.

The full arm and clock samples still fail the 100 ms freshness
requirement. The three longest arm gaps occurred within 2.07 seconds
of starting each native timing subscriber. Publication sequence
jumps and 84.75–254.31 ms DDS source-to-receive times at recovery
accompanied them. The independent ROS clock also had a 335.07 ms
callback gap in the second window. Physics, observer and heartbeat
did not have corresponding gaps at the arm-report scale. The
after-three-second column is a diagnostic cross-check and does not
relax admission. A follow-up should keep the receiver running across
the complete planning workload and isolate the subscriber-startup
delivery path while checking existing fault-admission criteria.
Current data do not establish a guest-wide or host-memory cause.

The unchanged 100 ms freshness, 4 mm attachment, and 0.02 rad tracking
limits stayed in force. No motion was admitted, so neither workstation
qualification nor occupied-slot planning proceeded. All managed sessions
were stopped and the 39 pending guard records were preserved. Existing
workstation, Batch 19, demonstrations, rollback profiles and
`boundary_checks.jsonl` were preserved. The 35 workstation regressions,
10 guard regressions, and separate persistent-reader pipe and timeout
checks passed offline.

## Evidence

- [Stock capture and duplicate-plugin engineering record](stock-and-loading-check.tar.zst)
- [Single-broadcaster controlled workloads](single-broadcaster-evidence.tar.zst)
- [Sustained persistent reader capture](persistent-validation-evidence.tar.zst)
- [Stationary runner](record_case.sh), [stock summary](stock-metrics/monitoring.json), [window summaries](metrics), and [archive checksums](SHA256SUMS).
