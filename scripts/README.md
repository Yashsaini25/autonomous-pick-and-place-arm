# Starting the simulator

From the workspace root, run `./scripts/start_sim.sh` to start Gazebo
headlessly with the cylinder table, three bins and seeded sample 1. The
script starts controllers and MoveIt, restores and checks the scene, and
does not command a sorting cycle or a return to saved start.

- `./scripts/start_sim.sh --scene cube` starts the archived cube scene.
- `./scripts/start_sim.sh --gui` opens a Gazebo client window.
- `./scripts/start_sim.sh --dry-run` shows the default actions.
- `./scripts/status.sh` reports the live scene, joints, controllers,
  attachments, memory and Gazebo/MoveIt pose consistency.
- `./scripts/stop_sim.sh` shuts down only registered simulator process groups;
  `--dry-run` lists them without stopping them.
- `./scripts/go_home.sh --dry-run` describes the checked return;
  `--execute` commands motion and should be used only with authorization.

Startup refuses an existing simulator or controller manager. It warns below
1.5 GiB of available memory and stops below 1 GiB. A fresh robot may start
away from its saved pose; inspect status and use a separately authorized
checked return if needed. Logs are under `logs/`.
