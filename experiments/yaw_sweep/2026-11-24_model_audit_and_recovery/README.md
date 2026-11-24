# Live model comparison and pre-grasp recovery

The live MoveIt URDF and SRDF matched `df0694c` under XML
canonicalization. The live XML adds the Xacro banner and uses compact
serialization. The live robot-state-publisher URDF matched the output
of the historical Gazebo launch after its controller-path substitution
and 50 mm TF world-origin adjustment. The tracked Gazebo URDF, controller
YAML, meshes, MoveIt configuration, and Gazebo launch were unchanged
relative to that commit.

- [Gazebo SDF field differences](gazebo_sdf_export_diff.csv) lists every XML leaf or attribute value that differed between the expanded live export and the historical spawn URDF converted with the current SDFormat installation. `<absent>` and `<empty>` distinguish a missing node from an empty node.
- [Gripper pivot comparison](gripper_pivot_comparison.json) gives all six pivots in their parent frames. The maximum observed deviation was 0.284 µm on joint 3. Joint 1 and the right guide matched to numerical precision.
- [Internal collision-pair matrix](internal_collision_pairs.csv) lists all distinct pairs among the 13 robot links in the shared MoveIt matrix. It records whether both links have Gazebo collision geometry, whether Gazebo enables self-collision for the pair, and the active MoveIt disable flag and SRDF reason.
- [Synchronized reopen joint trace](run1_joint_trace.csv) and [Gazebo pose trace](run1_pad_poses.csv) cover the 4 s reopen at pre-grasp.

The SDF export differences comprise 59 current pose or frame fields, 19
resolved mesh URI fields, four spawn or model-default fields, and 40
explicit serialization fields. Gazebo uses the spawned name `robotic_arm`
and a model Z of 0.05 m. The export adds `static=false`,
`self_collide=false`, per-link `enable_wind=false`, standard joint-stop
stiffness and dissipation, and empty surface sections on both finger
boxes. Collision shape dimensions and local poses matched, including
byte-identical collision meshes. Gripper limits and dynamics matched.

Gazebo self-collision is off at model level with no link or collision
override. Eight links have collision geometry and none of their 28
internal pairs is enabled. External scene collisions are separate.
Among all robot link pairs, MoveIt disables 32. No pair is disabled in
MoveIt while enabled as internal collision in Gazebo. Both the current
and archived server logs show DART. The running step is 1.000 ms,
matching the project’s `empty.sdf` launch baseline. The pre-crash live
robot SDF and a direct historical physics-step measurement were not
archived, so the historical comparison uses tracked inputs and the
retained logs.

After the abort, joints 1–4, left guide, and right guide measured
approximately `(0, +0.269781, −0.263985, +0.269258, +0.269514, 0)` rad.
The saved open command is zero. Joint 1 has limits `[−1.2, 0]` rad and
the right guide has limits `[−1.4, 0]` rad. Both were sitting at their
upper limits. During reopening they were already at their targets from
the first sample. The moving joints peaked at 2.208 s of simulation
time, with errors of 0.011483, 0.011237, 0.011461, and 0.011472 rad for
joints 2, 3, 4, and the left guide, respectively.

Both return trajectories passed live sampled validation with the gripper
open. The 40 mm rise used 221 points over 11.000 s and had a maximum
tracking error of 0.007459 rad. The OMPL segment used 114 points over
11.256 s and peaked at 0.009205 rad. The arm ended 0.001474 rad from the
saved start at the farthest joint. The read-only start check passed, and
the cube and supports retained their Gazebo poses.
