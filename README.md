# Autonomous pick-and-place robotic arm

ROS 2 workspace containing the current arm description, Gazebo launch setup,
MoveIt configuration, and Python joint trajectory controller. This is the
existing arm development setup; a complete autonomous perception and
pick-and-place pipeline is not yet implemented here.

## Packages

- `six_dof_robot_description`: meshes, controller settings, RViz/Gazebo launch files.
  The cylinder workflow uses `urdf/robot_fourbar_moveit_gazebo.urdf` for
  Gazebo and `urdf/robot_fourbar_moveit.urdf` for MoveIt.
- `six_dof_robot_moveit_config`: planning, SRDF, and ros2_control configuration.
- `robot_arm_control`: interactive joint trajectory action client.

Package names are preserved because ROS references depend on them. Despite the
six_dof package name, the current Python controller commands five arm joints.

## Build

Use a fresh terminal so the old workspace is not overlaid. The source machine
has ROS 2 Lyrical installed. Install missing package dependencies using rosdep
if needed, then build from this directory:

```bash
source /opt/ros/lyrical/setup.bash
rosdep install --from-paths src --ignore-src -r -y
colcon build --symlink-install
source install/setup.bash
```

## Run

For the cylinder sorting simulation, start the headless Gazebo server,
controllers, MoveIt and the seeded sorting scene with:

```bash
./scripts/start_sim.sh
./scripts/status.sh
./scripts/stop_sim.sh
```

Use `./scripts/start_sim.sh --scene cube` for the archived cube scene or
`./scripts/start_sim.sh --gui` to open a Gazebo window. Startup restores the
scene but does not run a sorting cycle or move the arm to saved start. Check
status and use the separately checked `./scripts/go_home.sh --execute` only
when that simulated motion is authorized. Startup refuses duplicate simulator
processes. It warns below 1.5 GiB available memory and stops below 1 GiB.

The default robot mass model is the preserved baseline. To select the
provisional, separately generated mass-and-inertia model in Gazebo and MoveIt:

```bash
./scripts/start_sim.sh --robot-model realistic
```

Use `--robot-model baseline` explicitly to select the baseline, or add
`--no-scene` to defer scene restoration. The realistic estimates and their
unverified mechanical assumptions are documented in the Batch 18A report;
they are not verified physical actuator limits.

Visualization:

```bash
ros2 launch six_dof_robot_description display.launch.py
```

Gazebo simulation:

```bash
ros2 launch six_dof_robot_description gazebo.launch.py
```

MoveIt demo (separate workflow):

```bash
ros2 launch six_dof_robot_moveit_config demo.launch.py
```

In another terminal, source ROS and this workspace's `install/setup.bash` before
running the interactive controller against a running trajectory server:

```bash
ros2 run robot_arm_control arm_controller
```

## What belongs on GitHub

Track this README, `.gitignore`, `docs/`, and all three packages in `src/`,
including STL meshes, URDFs, configuration, launch files, and package manifests.
Generated `build/`, `install/`, `log/`, caches, and backup files are ignored.
The repository excludes generated build artifacts and local experiment backups.

See `docs/FILE_SELECTION.md` for what was copied and what was left behind.

The provisional arm-effort profile is selected with
`scripts/start_sim.sh --robot-model realistic --actuator-profile provisional`.
It starts a runtime-verified guard and watchdog. A prior actuator emergency
remains recorded; a fresh calibrated startup requires explicit authorization
and exact `--prior-stopped-guard` session IDs. The Batch 18B report records
the original stop and the successful fresh-session retry.
`--actuator-profile baseline` is the default. The qualified mass-only model uses
`scripts/start_sim.sh --robot-model realistic`.

Batch 18C is deferred. The single-actuator parallel-jaw bench held a cylinder
but changed the finger collision sweep. The original-geometry rotary bench
tracked the closure and reached a stable gap but failed the cylinder retention
test. The qualified startup profiles retain the original gripper. The
[Batch 18C report](experiments/cylinder_sorting/2026-12-04_batch18c/REPORT.md)
contains the bench commands, evidence and remaining validation steps.


Batch 18E adds guarded Gazebo performance settings. Start the qualified model
with `scripts/start_sim.sh --robot-model realistic --actuator-profile provisional --performance-profile reference`.
The selectable model ceilings are `reference`, `velocity-0.75`, `velocity-1`,
`velocity-1.5`, `velocity-2`, and `velocity-3`. The guarded simulator also
accepts `--controller-profile gain-0.2` independently of the velocity
selection. The independent guard applies the 0.02 rad arm tracking limit.
The [Batch 18E continuation report](experiments/cylinder_sorting/2026-12-04_batch18e_continuation/REPORT.md)
records the qualified settings, measured speeds and original 218.88 s rollback.

The sorting wrapper accepts `SORTING_LIFT_TIMING=reference|half|quarter`,
`SORTING_DESCENT_SCALE=1|0.75`, and `SORTING_PREPARED_CARRY=0|1`. Execution distance diagnostics are enabled
by default and can be separately compared with `SORTING_EXECUTION_DISTANCES=0`.
The optional `SORTING_FREE_SCALE`, `SORTING_CARRY_SCALE`, and
`SORTING_RETURN_SCALE` request a factor of 1 or 0.85. Free-space acceleration
can be bounded at 0.6 or 0.4 rad/s² with `SORTING_FREE_ACCELERATION`.
The retimer lengthens a requested move when required by its velocity or
acceleration limits. Default values select the Batch 18B timing.
