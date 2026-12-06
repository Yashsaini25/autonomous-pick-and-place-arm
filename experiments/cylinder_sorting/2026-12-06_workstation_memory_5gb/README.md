# Workstation VM memory comparison

The operator reduced the Ubuntu VM allocation from 6 GB to 5 GB and
reported that the four vCPUs and remaining virtualization settings stayed
fixed. The guest after reboot reported 4,485,800 KiB RAM, four CPUs and
4,194,300 KiB swap. The corresponding usable RAM at 6 GB was 5,515,944 KiB.
The diagnostic implementation and robot configuration come from
`579b8eb`. The checkout includes the handoff-only commit `5fce875`.

The experiment repeats the robot-only, integrated default-DDS and
integrated same-iteration observer windows from the prior study. Each is a
stationary 120-second headless recording with the realistic robot,
provisional actuators, gain 0.2, 1.0 rad/s configured arm limit, 100 Hz
controller and 1 ms physics step. Both integrated cases start private
three-object planning at the saved `PLAN_ONLY` boundary. The robot-only
case leaves the world unstaged. MoveIt trajectory execution stays disabled.
[6 GB protocol and evidence](../2026-12-06_workstation/PROGRESSION.md)

The existing independent actuator guard remains active. The 1.5 GiB
guest memory warning, 1 GiB mandatory available-memory floor, planning
runner RSS rules and 100 ms motion-admission requirement apply. The guest
scheduler sampler and the independent 5 ms heartbeat use monotonic clocks.
The observer measures the physics-state source independently of native DDS
controller feedback.

## Matched 120-second windows

Times are UTC. Both integrated runs completed the three private plans.
The guards remained active through each capture and the shutdown latches
were preserved.

| 5 GB configuration | Start | End | Phase samples | Lost iterations |
| --- | --- | --- | ---: | ---: |
| Robot only | 15:09:01 | 15:11:01 | 117,540 | 0 |
| Integrated, default DDS | 15:12:27 | 15:14:28 | 113,920 | 0 |
| Integrated, same-iteration observer | 15:15:32 | 15:17:33 | 112,500 | 0 |

Each cell shows 6 GB → 5 GB. DDS delivery is the arm source-to-DDS-receive
interval. Feedback and clock gaps are between advancing native callbacks.
The scheduler sampler is separate from the independent heartbeat.

| Metric | Robot only | Integrated, default DDS | Integrated, observer |
| --- | ---: | ---: | ---: |
| Maximum simulation step gap, ms | 681.78 → 6.61 | 101.99 → 102.63 | 102.08 → 109.56 |
| Maximum ten-step gap, ms | 737.21 → 19.88 | 117.29 → 115.37 | 112.88 → 123.41 |
| Steps over 100 ms | 1 → 0 | 3 → 6 | 3 → 6 |
| Physics Update p99 / max, ms | 0.41 / 17.69 → 0.35 / 3.61 | 1.29 / 4.91 → 1.25 / 5.99 | 1.51 / 11.13 → 1.33 / 6.92 |
| Guest scheduler sample max gap, ms | 620.34 → 18.69 | 25.04 → 22.98 | 28.07 → 30.85 |
| Independent heartbeat p99 / max, ms | unavailable → 5.54 / 9.43 | 6.02 / 10.04 → 6.04 / 9.63 | 6.22 / 17.39 → 6.10 / 9.94 |
| Arm feedback max gap, ms | 738.40 → 17.95 | 116.31 → 115.43 | 113.80 → 113.03 |
| ROS clock max gap, ms | 679.74 → 6.55 | 102.05 → 101.72 | 102.03 → 113.75 |
| DDS arm p99 / max, ms | 1.18 / 3.81 → 1.04 / 330.56 | 1.67 / 4.75 → 1.51 / 4.28 | 1.85 / 6.25 → 1.61 / 6.19 |
| DDS receive to arm callback p99 / max, ms | 0.89 / 3.08 → 0.81 / 3.69 | 1.07 / 5.21 → 1.04 / 3.96 | 1.20 / 4.70 → 1.16 / 4.64 |
| Simulation real-time factor | 0.9680 → 0.9795 | 0.9457 → 0.9492 | 0.9237 → 0.9374 |

The 5 GB robot-only DDS maximum was in the subscriber's initial delivery
burst. Nine advancing samples had DDS delivery times above 100 ms, all
within 0.22 ms of the first arm callback. The maximum after the first
second was 3.88 ms. The full-window maximum remains in the table.

| Observer metric | 6 GB | 5 GB |
| --- | ---: | ---: |
| Records / dropped sequence positions | 11,085 / 0 | 11,249 / 0 |
| Collection callback p99 / max, ms | 0.147 / 1.495 | 0.142 / 1.201 |
| Producer-to-collector p99 / max, ms | 1.136 / 6.439 | 1.043 / 4.739 |
| Producer source gap p99 / max, ms | 16.378 / 111.441 | 15.586 / 123.118 |
| Collector receipt gap p99 / max, ms | 16.427 / 111.549 | 15.605 / 123.113 |

| Resource metric | Robot only, 6 GB → 5 GB | Integrated DDS, 6 GB → 5 GB | Integrated observer, 6 GB → 5 GB |
| --- | ---: | ---: | ---: |
| Gazebo CPU, % of one core | 68.86 → 67.05 | 79.89 → 79.48 | 83.75 → 79.73 |
| Guest minimum available, MiB | 2,190.7 → 1,553.1 | 2,058.6 → 1,562.8 | 2,088.0 → 1,503.9 |
| Peak guest swap used, MiB | 148.86 → 47.73 | 148.86 → 219.61 | 151.11 → 181.82 |
| Guest pages swapped in / out | 0 / 0 → 198 / 468 | 4 / 0 → 6,236 / 20,399 | 0 / 0 → 387 / 4,059 |
| Guest major faults | 14 → 139 | 1 → 3,616 | 1 → 217 |
| Gazebo process group peak swap, MiB | 0 → 0 | 0 → 31.09 | 0 → 0 |
| Main-thread runnable wait, s | 10.06 → 9.29 | 22.17 → 20.63 | 24.23 → 22.81 |
| Main-thread voluntary / involuntary switches | 229,281 / 75,948 → 236,029 / 76,171 | 187,514 / 218,201 → 191,450 / 220,488 | 173,786 / 227,486 → 187,350 / 210,039 |

The robot-only capture did not reproduce the 6 GB guest-wide interruption.
The integrated heartbeat also remained below 10 ms in both 5 GB windows.
The default-DDS window still had six approximately 100 ms stalls. Its
longest step spent 101.28 ms between the phase marker's PostUpdate and the
next step's PreUpdate, with less than 1.23 ms spent in physics Update.
Independent guest samples continued while the Gazebo main thread slept in
`futex_do_wait`. The observer's longest source gap increased by 11.68 ms
despite faster collection. Both integrated windows failed the existing
100 ms freshness requirement.

Guest swap traffic rose at 5 GB, particularly during integrated private
planning with default DDS. The observer case crossed the 1.5 GiB warning
threshold and the guard recorded 71 warnings. All three remained above
the 1 GiB floor. Guest metrics alone
leave the change in macOS memory pressure undetermined. The 6 GB host
snapshot was taken outside the reference windows. Timestamped host
observations for these new windows are maintained by the operator.

The first idle control overlapped robot startup and the first 11 seconds
of the robot-only capture. The robot run's regular sampler and heartbeat
also ran throughout. The observer wrapper was edited for the later
diagnostic during its capture. The wrapper exited before writing the
end marker and summary, then shut down Gazebo through its cleanup trap.
The collectors had already finished. The end time above uses the
collector's monotonic endpoint and the native ROS clock offset. The
phase, DDS, observer, scheduler and heartbeat files were analyzed directly.

The clean idle control ran from 15:22:00 to 15:24:00 UTC with Gazebo
stopped. Its heartbeat p99 / maximum were 6.57 / 16.91 ms, compared
with 7.12 / 9.32 ms in the 6 GB idle control. It saw no swap-out
and 118 pages swapped in.

## PostUpdate worker trace

A separate default-DDS capture ran from 15:19:22 to 15:21:24 UTC at 5 GB
with added worker instrumentation. All three private plans passed. The
profiler received 106 coverage records and seven completion-barrier
waits of at least 20 ms. Four workers appeared in every record.
The worker's timing includes the actual plugin callback and records
when the worker reaches the completion barrier.

| Iteration | Last worker | Main wait, ms | Callback wall / thread CPU, ms | Last arrival to main release, ms |
| ---: | --- | ---: | ---: | ---: |
| 42,391 | SceneBroadcaster | 106.502 | 106.409 / 0.047 | 0.097 |
| 42,767 | SceneBroadcaster | 100.658 | 100.593 / 0.117 | 0.033 |
| 120,546 | SceneBroadcaster | 100.326 | 100.209 / 0.059 | 0.051 |
| 91,036 | SceneBroadcaster | 99.943 | 98.166 / 0.052 | 0.278 |
| 43,101 | SceneBroadcaster | 99.923 | 99.887 / 0.042 | 0.021 |
| 113,660 | Diagnostic phase marker | 46.076 | 0.002 / 0.003 | 0.056 |
| 113,667 | Diagnostic phase marker | 41.661 | 0.003 / 0.004 | 0.652 |

The five approximately 100 ms waits were gated by TID 8807 inside
`SceneBroadcaster::PostUpdate`. It arrived 98.15–106.41 ms after the
next-to-last worker. The main thread passed the barrier within 0.28 ms
of its arrival. Its callback consumed at most 0.118 ms of thread CPU.
The callback path includes scene graph access, transport checks and
publication, and conditional state service work. These timings locate
the delay inside the callback and leave the internal wait and its owner
unidentified. [Gazebo SceneBroadcaster source for the installed version](https://github.com/gazebosim/gz-sim/blob/gz-sim10_10.5.0/src/systems/scene_broadcaster/SceneBroadcaster.cc#L330)

The two shorter barrier waits occurred near a broader interruption.
The diagnostic marker itself took under 3 μs wall time in each case.
The window also recorded a 246.40 ms step, 337.23 ms arm feedback gap,
139.91 ms guest heartbeat gap and 181.03 ms scheduler gap. The scheduler
and heartbeat interruptions accompanied the group of slow steps around
monotonic 981–983 s, approximately 15:20:40–15:20:43 UTC. Thus the 5 GB
guest still experienced broader interruptions in the separate window
with worker tracing enabled. Its RTF was 0.904. This window leaves
the timing cost of the hooks and background scheduling effects
unseparated.

The profiler is limited to the installed AArch64 libgz-sim 10.5.0
build ID `7781036bf44b57b478357bd6db06d7fe58835cf5`, SHA-256
`f1be691b0a02787183e285391b3ed49e3586b3c78ec8513f81c136cc7d9bdc8f`.
It forwards each callback once with the original arguments and still uses
Gazebo's barriers. The diagnostic records timestamps and thread CPU time
in fixed worker slots and sends nonblocking datagrams for long waits and
every 1,024 cycles for coverage. It wraps the worker setup vector at call
return `0x1410cc` and measures start/stop calls at main return addresses
`0x13d61c`/`0x13d624` and worker return addresses
`0x13d194`/`0x13d1ec`.
[Gazebo worker and barrier source for the installed version](https://github.com/gazebosim/gz-sim/blob/gz-sim10_10.5.0/src/SimulationRunner.cc#L604)

Build the separate Release library from this directory with ROS sourced.
Verify the libgz-sim hash above before use. For a reviewed, stationary
default-DDS startup from the matched protocol, pass the new library
and a fresh absolute Unix socket to the existing `--server-wait-profiler`
option. Supply that socket as the seventh argument to
`record_progression.sh`, leaving the sixth argument empty.
Run `python3 analyze_workers.py CAPTURE/phases.waits.txt` to validate
the worker rows and reproduce the barrier timings.

## Qualification

The 5 GB allocation yielded a quieter robot-only window and higher RTF
in all three matched windows. Both integrated configurations still
failed freshness. The same-iteration source gap reached 123.12 ms,
and guest paging rose. The experiment leaves the host-pressure
contribution open and establishes no sustained admission pass.
Three-object execution and five-object planning and execution remain held.
All four managed diagnostic sessions stopped with the guard records
retained. Robot motion settings, rollback profiles and the pre-existing
working copy of `boundary_checks.jsonl` were preserved.

[Raw 5 GB recordings, resource metrics and guard records](memory-5gb-evidence.tar.zst)
