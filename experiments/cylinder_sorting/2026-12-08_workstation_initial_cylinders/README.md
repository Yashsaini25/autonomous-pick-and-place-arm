# Stationary three-color planning with preloaded cylinders

The local variant builds the Gazebo world and `initial-scene-layout.json`
from one three-color layout. The same Gazebo SDF generator supplies the
six fixtures and three dynamic cylinders. The station reloads the shared
layout, verifies it against the approved fixture geometry, pickup poses,
and slot assignments, and uses its cylinder IDs throughout verification
and private planning.

The prepared command keeps the existing `--wait-for-assets` startup and
the 100 ms guard. Use a fresh preview directory and the exact reviewed
guard list.

```bash
bash experiments/cylinder_sorting/2026-12-08_workstation_startup_clock/run.sh \
  "$preview" "$reviewed" --dry-run --preupdate --initial-arm --three-color \
  --initial-fixtures --initial-cylinders --retry-joint-axis-readback
```

The stationary workflow checks the runtime joint axes and limits,
fixtures and cylinder poses, and the full Gazebo and MoveIt scenes.
It mirrors verified geometry into MoveIt and checks the saved-start
state and joint drift. Gazebo staging neither spawns nor removes
models in this mode. Fresh same-iteration observer preflight precedes
the existing GREEN-1, RED-1, and BLUE-1 private plans and return-path
checks. The launcher checks all three plan results and uses managed
shutdown. Live validation requires separate authorization.

The dry run, SDFormat validation, exact ID and pose comparison,
altered-layout rejection, and 21 offline tests passed. The prepared
workspace keeps the existing local launch and staging dependencies.
