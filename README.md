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

The experimental arm-effort profile is selectable for inspection with
`scripts/start_sim.sh --robot-model realistic --actuator-profile provisional --dry-run`.
Actual startup with this profile is currently gated pending integration of independent
wrench monitoring, checked cancellation and verified simulator pause or shutdown,
followed by staged validation. `--actuator-profile baseline` is the default;
`scripts/start_sim.sh --robot-model realistic` retains the qualified mass-only model.
See `experiments/cylinder_sorting/2026-12-03_batch18b/REPORT.md`.

Batch 18B includes isolated pause and shutdown experiments, but its emergency
helpers are not yet wired into the production runner. The provisional actuator
startup gate remains closed; see the Batch 18B report for the remaining tests.

A candidate independent guard and managed-group emergency shutdown adapter are
under development. Their combined startup and goal-interlock paths are not yet
validated; do not use them to bypass the provisional actuator startup gate.
