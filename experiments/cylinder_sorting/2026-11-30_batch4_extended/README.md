# Extended open-bin drop map and Batch 4 checks

## Map

`drop_map_extended.jsonl` is the append-only raw record for the extended
polar grid: radii 100–230 mm and azimuths 0–160°, both at 5° increments.
The final CSV and heatmap merge 506 already evaluated Batch 3 points with
385 newly evaluated points. There are 349 full carry/opening preview passes,
495 bin/table footprint overlaps, 26 release IK failures and 21 carry or
opening validation failures. No row was blocked only by the unchanged
pickup joint 2 cap. Each CSV row retains its IK result, residual, joint 2,
carry/release clearances, cap status, and reason.

The extension is plan only. It uses the same pickup, carry-height release,
and private collision checks as the Batch 3 study. The map's tested bin yaw
is recorded per row (0° for this grid). The red site (145 mm, 15°) was at
the old grid's minimum azimuth; the green site (210 mm, 35°) was at the old
grid's maximum radius. Both are interior points in the extended grid.

## Gravity and layout comparisons

`gravity_moments.json` contains release postures and signed static gravity
moments at joints 2 and 3 for all 190 full-preview sites passing the map's
table and saved-arm clearance filters. The calculation uses the URDF
inertial masses in `src/six_dof_robot_description/urdf/robot_fourbar_moveit.urdf`
plus a separate 20 g cylinder payload. These are modeled static moments,
not measured actuator loads; the printed arm may differ from the URDF.

The current red/green pair has a sum of absolute joint 2 and 3 moments of
2.3339 N·m across the two release poses. The lowest-moment map pair,
(140 mm, 10°) and (145 mm, 155°), fails the configured-yaw saved-arm
clearance with only 38.203 mm at the first site. The best pair that passes
the exact −10° yaw clearance query is (140 mm, 5°) and (145 mm, 155°):
table gaps 43.052 and 23.134 mm, saved-start arm clearances 40.781 and
45.625 mm, and bin-edge gap 205.289 mm. Its paired moment metric is
1.7593 N·m. Release paths for alternate grid sites were not re-previewed
at −10° yaw; their recorded full previews use the map yaw.

Three bins fit the extended-grid geometry. One exact −10° yaw clearance
example is (150 mm, 0°), (160 mm, 155°), and (190 mm, 30°). Their saved
start arm clearances are 53.047, 60.078 and 80.703 mm. Their table gaps
are 56.857, 22.631 and 21.144 mm; the three bin-edge gaps are 232.269,
26.082 and 230.347 mm. The sampled carry/opening previews for these sites
are still at the map yaw.

## Live startup result

The approved `start_sim.sh --headless --scene cylinder` run spawned and
independently read back the pick table, red and green bins, and the seeded
red cylinder in both Gazebo and MoveIt. All positions matched within
0.1 mm and MoveIt reported no collision at saved start. The restore then
tripped the 0.0001000 rad joint-drift guard: arm joints did not change, but
open-gripper joint 1, joint 3 and the right guide changed by +0.000112720,
+0.000109557 and +0.000103925 rad. Controllers remained active. No drops
or arm motion followed; the conditional default-scene changes were not
made.

The VM restart comparison, previous-boot journal query and memory samples
are documented in `PROJECT_STATUS.md`. The successful map sweep's memory
log is `memory-extended.csv`; gravity and selected-clearance query memory
logs are also retained alongside their outputs.
