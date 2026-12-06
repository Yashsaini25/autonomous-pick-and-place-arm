# Persistent multi-object presentation demonstration

This experiment is separate from Batch 19. The runner uses the qualified
robot, timing, planner and motion guards with a visually marked version of
the existing rotated pickup box. Its Gazebo collision geometry and MoveIt
planning box remain identical. All cylinders are created once at setup.
Planning and execution use unique identities and keep the passive
cylinders in both worlds. The final boundary checks replace the
single-object reset operation.

## Workspace

The physical support is 60.32 × 197.81 × 40.00 mm, centred at
(0.0117521, 0.1343275, 0.0200000) m with 85° yaw. The top remains at
0.040 m. The local axis-aligned grid has 10 mm spacing and the centre
lines have higher contrast. Its marks belong only to the visual mesh
and do not protrude above the collision surface. The arm base and bin
poses are unchanged. The regular grid provides a reference for a
future fixed overhead camera.

| Order | Source sample | Colour | World XYZ (m) |
| --- | --- | --- | --- |
| 1 | 14 | Green | (0.03804177, 0.13541382, 0.050) |
| 2 | 16 | Red | (0.01248093, 0.15326829, 0.050) |
| 3 | 13 | Blue | (−0.03881450, 0.14407419, 0.050) |

## Commands

Use a new guarded startup and append one explicit `--prior-stopped-guard ID`
for each reviewed, authorized historical latch. Preserve the latches. For
a visual demonstration add `--gui` and use the existing RViz launch in a
separate sourced terminal.

```bash
source /opt/ros/lyrical/setup.bash
source install/local_setup.bash
scripts/start_sim.sh --no-scene --robot-model realistic --actuator-profile provisional \
  --controller-profile gain-0.2 --performance-profile velocity-1
scripts/status.sh
mkdir -p logs/presentation-multi
export OPENBLAS_NUM_THREADS=1
demo=experiments/cylinder_sorting/2026-12-06_presentation_multi_object/demo.py
run="logs/presentation-multi/three-$(date -u +%Y%m%dT%H%M%SZ)"
python3 "$demo" "$run" --execute
```

Omit `--execute` for scene setup and planning-only checks. That run leaves
the checked objects in place. Use a fresh scene and evidence directory
to start an execution run. With `--execute`, all three private plans must
pass before any motion. A failed run preserves the scene. Read
`status.json`, `planning.json` and the available per-object records under
the printed evidence path. The original single-object demonstration and
rollback commands remain in the existing presentation instructions.

- [Completed three-object report](REPORT.md)
- [Coordinate-based workspace figure](workspace.svg)
- [Gazebo final overview](gazebo-final-overview.png) and [overhead screenshot](gazebo-final-overhead.png)
- [Archived planning, motion and scene evidence](evidence.tar.gz)
- [Qualified single-object fallback](../2026-12-05_batch19_continuation/presentation/SYSTEM_AND_DEMO.md)

For read-only progress while a demonstration runs, use
`watch -n 1 cat "$run/status.json"`. The regular `scripts/status.sh`
is designed around a single active cylinder and can return nonzero on
the verified multi-object scene. Use the demo status and recorded
per-object boundary checks to confirm the multi-object result.
