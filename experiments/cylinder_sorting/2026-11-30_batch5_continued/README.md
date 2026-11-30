# Batch 5 continuation

`pickup_moments.json` records 60 private pickup previews across the sampled
140–155 mm, 50–120° region, with URDF gravity moments at descent and carry.
All passed. Maxima of absolute joint 2/3 moments were 0.912745/0.046473 N·m
at descent and 0.837917/0.070819 N·m at carry. These are sampled estimates;
the physical arm's masses and continuous-region extrema are not verified.

`candidate_moments.csv` records joint 1 and joint 2/3 release moments for
190 geometry-eligible candidates. Other full-preview rows lack recovered
postures and are marked explicitly. `selection.json` contains the lowest
maximum-joint-2 triple and its combined 0°-yaw previews, including seeded
pickup previews. The chosen polar coordinates are (145 mm, 160°),
(140 mm, 15°), and (200 mm, 135°). Signed joint 2/3 release moments are
(0.824969, 0.163985), (0.870984, 0.005068), and (1.044373, 0.288609) N·m.

The approved headless startup verified all objects and passed the corrected
joint guard. The drop test (`drop_results.json`) recorded five contained
red drops and one contained green center drop, with no wall approach in
the sampled poses. The next green +10 mm set_pose was not confirmed; the
test stopped. Read-only status subsequently found the cylinder at that
offset in Gazebo. Its original pick pose remains in MoveIt. The arm and
gripper were not commanded, and home and cycle were skipped. The local
drop helper accepts the collision-checked startup pose because the user
ordered drops before home; it retains the before/after drift check.

The memory logs record 30-second samples. The long private sweep's minimum
available memory was 2,331.7 MiB; the short drop test's sample was 2,487.2
MiB. No memory stop occurred.
