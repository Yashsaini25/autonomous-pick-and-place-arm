# Gazebo yaw sweep

The preview uses the saved center in `PROJECT_STATUS.md`: world
(0.0704614, 0.1410042, 0.05) m. It enumerates the existing planner's
face and heading grid, retains one fully checked trajectory per passing
face and heading, and derives jaw yaw from commanded forward kinematics.
This is a bounded search over that grid.

The live sweep plans from the measured arm, gripper, and cube state.
Each Gazebo yaw command preserves the current cube position. Contact
and release can physically move it. The CSV records the measured start
position for each trial in its notes. Edge distances and pad angles are
computed from the commanded grasp on the pre-closure cube pose. They are
geometric estimates. A live rise measurement determines lift success.

Run from the workspace root with the existing overlay sourced.
`preview.py` writes the Phase 0 JSONL and refuses to overwrite it.
`run.py` runs Batch 2 after the preview. It keeps a copy of the Batch 1
CSV and adds the new rows to the expanded schema. In Batch 2, closure
translation and rotation are recorded and the 4 mm rise check controls
whether the extra lift runs. The 0.5 mm release target accepts measured
clearance up to 3 mm. Planner rejections before any commanded approach are candidate
eliminations. Collision predictions during a selected recovery or after
gripper closure stop the batch before the next command.

`report.py` generates the summary and SVG from whatever results are
available, including a partial batch. It counts a closure rejection or
a missing plan separately from a lift failure.
