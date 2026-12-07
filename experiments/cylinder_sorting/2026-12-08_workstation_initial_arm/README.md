# Initial-world arm startup comparison

The saved delayed-spawn run `20261207T192343Z-49765` stalled in
iteration 5905. These times use the realtime-to-monotonic offset from
the production DDS callback at the start of the 2178.312 ms clock gap.

| Milestone | Monotonic seconds |
| --- | ---: |
| UserCommands starts | 39425.397322616 |
| ROS DDS clock gap starts | 39425.397661368 |
| Controller manager starts loading | 39425.532507641 |
| Gazebo reports “Waiting RM to load and initialize hardware” | 39425.556088454 |
| Controller manager receives robot description | 39425.713673746 |
| GazeboSimSystem activates | 39425.728620036 |
| Resource manager ready | 39425.728762245 |
| UserCommands returns | 39427.557930006 |
| Phase recorder reaches Update | 39427.558933758 |
| ROS DDS clock publication resumes | 39427.575972471 |
| First recorded controller update-path marker, the period warning | 39427.576666431 |
| First joint states arrive at the production receiver, stamp 9.086 s | 39430.836385356 |

Hardware readiness follows the wait warning by 172.674 ms. The
update-path marker follows readiness by 1847.904 ms. The warning and
hardware initialization fall inside UserCommands, which took 2160.607 ms
wall time and 131.072 ms of thread CPU. The first internal controller
manager update has no dedicated trace, and the logs do not attribute
the remaining time inside UserCommands to a particular wait.

## Dry run

From the repository root, use the previously reviewed exact pending
guard IDs and a fresh directory under `logs/`.

```bash
bash experiments/cylinder_sorting/2026-12-08_workstation_startup_clock/run.sh \
  "$preview" "$reviewed" --dry-run --preupdate --initial-arm
```

The new variant runs the ordinary spawn URDF through installed SDFormat
and adds that model to the passive startup world as `robotic_arm` at
`z = 0.05 m`. It uses the same profile settings, controller YAML, meshes
and TF robot description as delayed spawn. The dry run checks the
reviewed latch set and binary hashes, generates the SDF, and writes
`commands.txt`. Run `gz sdf --check` on `initial-arm.sdf` in the
sourced workspace to validate the generated world without starting Gazebo.

The authorized live equivalent would wait for all six existing listeners,
including both Unix sockets, before starting the managed robot state
publisher and clock bridge. It checks the exact transient-local
`/robot_description` before issuing the timestamped Gazebo launch. The
world contains the arm from startup. Only the existing controller
spawners run after Gazebo responds, on their ordinary timers. The
100 ms guard, stationary admission interlock, library-verification
checks, and managed shutdown remain in use. No staging or planning step
is part of the capture. A live run requires separate authorization.

After a capture, run the startup clock experiment's `align.py` on its
run directory. It reports first observed clocks relative to both the
managed startup request and the timestamp immediately before server
launch, plus Gazebo callback gaps and ROS callback or DDS source gaps
over 100 ms. First receive time includes discovery and delivery. Use the
recorded simulation stamp and earliest physics marker to bound trace
coverage. For older captures without the server launch marker, the
server-relative measurements are null.

## Initial-world result

Session `20261207T193913Z-51914` verified all six listeners before
startup and verified the live arm pose at `(0, 0, 0.05)` m with zero
rotation. The first Gazebo Transport clock arrived 2226.473 ms after
server launch. The native and production ROS receivers logged their
first clocks at 2217.240 and 2226.853 ms.

The initial world still exhibited a 2.604 s gap after the clock started
advancing. The Gazebo clock's system stamps separated by 2603.916 ms
and consecutive ROS DDS source stamps separated by 2603.983 ms,
both between 0.054 and 0.055 s of simulation time. Controller-manager
loading and hardware readiness occurred during the gap. The guest
heartbeat continued. Phase coverage began at iteration 55, so there is
no callback attribution for the gap.

Joint-state broadcaster, arm and gripper activation confirmations arrived
26.453, 28.508 and 30.677 s after server launch. The managed launcher
confirmed guard readiness at 55.914 s. Verified shutdown preserved
all 55 existing latches and the new shutdown latch. Raw evidence,
first-clock and gap summaries, and the shutdown verification are in
the local `logs/workstation-initial-arm-live-20261207T193910Z/` directory.
