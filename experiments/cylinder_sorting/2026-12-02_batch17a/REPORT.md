# Batch 16 closure and Batch 17A investigation

Batch 16 is closed with 19 attempted samples; sample 20 is UNATTEMPTED. Historical classifications and the sustained memory stop are unchanged.

Complete protocol: 7/19; Wilson 95% 19.1%–59.0%. Physical sorting: 11/11 determinate; Wilson 95% 74.1%–100.0%; 11/19 of all attempted. FAILED 0, ABORTED 12, physical unknown 8. Automatic recoveries: 9.

| Sample | Colour | Pickup X, Y (m) | Protocol | Failure evidence |
|---:|---|---|---|---|
| 1 | red | -0.01720, 0.13931 | SUCCESS |  |
| 2 | green | 0.09169, 0.12238 | SUCCESS |  |
| 3 | red | -0.04689, 0.14347 | SUCCESS |  |
| 4 | red | 0.08473, 0.12324 | SUCCESS |  |
| 5 | blue | 0.03296, 0.13693 | ABORTED | Gazebo failed to confirm cylinder remove. |
| 6 | green | -0.05622, 0.12972 | ABORTED | Lost Gazebo cylinder feedback. |
| 7 | blue | -0.00806, 0.14918 | ABORTED | Gazebo world empty did not answer. Check the Gazebo server log. |
| 8 | blue | -0.06419, 0.13765 | SUCCESS |  |
| 9 | blue | 0.05819, 0.13477 | ABORTED | Gazebo world empty did not answer. Check the Gazebo server log. |
| 10 | green | 0.09072, 0.11446 | ABORTED | Pickup preview failed: 40 mm descent: private collision check failed |
| 11 | green | 0.01301, 0.15217 | ABORTED | Gazebo world empty did not answer. Check the Gazebo server log. |
| 12 | red | 0.05033, 0.14126 | ABORTED | collision |
| 13 | blue | -0.03881, 0.14407 | SUCCESS |  |
| 14 | green | 0.03804, 0.13541 | ABORTED | Pickup planning exhausted three attempts: Pickup preview failed: 40 mm descent: private collision check failed / closure: private collision check failed / Pickup preview failed: 40 mm descent: private collision check failed / closure: private collision check failed / Pickup preview failed: 40 mm descent: private collision check failed / closure: private collision check failed |
| 15 | red | -0.00474, 0.14336 | ABORTED | Interrupted during planning to enforce exhausted six-recovery limit; no motion sent |
| 16 | red | 0.01248, 0.15327 | SUCCESS |  |
| 17 | blue | 0.04312, 0.14521 | ABORTED | Pickup planning exhausted three attempts: Pickup preview failed: closure: private collision check failed / Balanced jaw gaps exceed the existing contact bounds / 40 mm descent: private collision check failed / Pickup preview failed: closure: private collision check failed / Balanced jaw gaps exceed the existing contact bounds / 40 mm descent: private collision check failed / Pickup preview failed: closure: private collision check failed / Balanced jaw gaps exceed the existing contact bounds / 40 mm descent: private collision check failed |
| 18 | blue | -0.03046, 0.14857 | ABORTED | Pickup planning exhausted three attempts: Pickup preview failed: closure: private collision check failed / Balanced jaw gaps exceed the existing contact bounds / 40 mm descent: private collision check failed / Pickup preview failed: closure: private collision check failed / Balanced jaw gaps exceed the existing contact bounds / 40 mm descent: private collision check failed / Pickup preview failed: closure: private collision check failed / Balanced jaw gaps exceed the existing contact bounds / 40 mm descent: private collision check failed |
| 19 | red | 0.05087, 0.13508 | ABORTED | Pickup planning exhausted three attempts: Pickup preview failed: 40 mm descent: private collision check failed / closure: private collision check failed / Pickup preview failed: 40 mm descent: private collision check failed / closure: private collision check failed / Pickup preview failed: 40 mm descent: private collision check failed / closure: private collision check failed |
| 20 | green | -0.06178, 0.13697 | UNATTEMPTED | memory growth hold |

## Preview and runtime comparison

| Aspect | Earlier grid and preview | Runtime |
|---|---|---|
| Positions | 60 sampled grid positions; does not prove coverage of random positions | Seed 20261129 sampled coordinates |
| Scene | Batch 5 analyze.py invokes Preview.pickup without extra fixture objects for grid; pickup_point builds table and target | OneCycle.prepare supplies bin fixtures to Preview.pickup |
| Start and jaw | Preview constructs saved-start state with open jaw; task_pick precloses by 0.025 rad | Runtime executes preclose then revalidates the approach from measured state |
| Candidate order | pickup_point sorts balanced candidates by residual and clearance; ascertain which specific grid driver was used before attributing a difference | Preview.pickup tries preferred seed then geometry candidates in generator order |
| Grasp and IK | Geometry.candidates, balance and task_pick; grid driver Preview.pickup uses same code family | Preview.pickup uses natural azimuth minus 65 degrees, nominal 41.96 degrees, seeded IK |
| Collision permissions | task_pick permits finger/target contact during closure only; descent checked in open scene | Same private task_pick; measured pregrasp is checked again against runtime scene |
| Interpolation | plan_descent builds 80 knots and replays timed path; task_pick uses same validator | Same pickup preview; free-space execution replays a retimed path with measured start |
| Padding and geometry | No verified historical private scene snapshot available | Current configuration cannot establish historical scene equivalence |

Relevant code: 2026-11-30_batch5_continued/analyze.py, 2026-11-29_open_bins/drop_preview.py Preview.pickup, 2026-11-27_plan_only/cylinder_preview.py pickup_point/task_pick/Check, 2026-12-01_batch16/one_cycle.py prepare/execute, and src/robot_arm_control/robot_arm_control/plan_measured_pick.py plan_descent/replay. The difference between grid positions and randomized samples and inclusion of fixtures are established; whether either caused a rejection is unknown.

The installed MoveIt C++ PlanningScene checkCollision and getCollidingPairs can expose pair names and penetration depth. GetStateValidity returns contacts but uses the shared scene; it cannot establish historical private-scene contacts without proving identical scene and allowed collision matrix. Existing Python collision result conversion fails on contacts. Historical private scenes and complete candidate trajectories were not saved. A private C++ diagnostic, its valid/invalid controls, reconstructed samples, and alternative IK/orientation experiments remain outstanding; no collision pair or causal claim is established.

Recommended next steps: serialize each private PlanningScene and candidate trajectory with interpolation indices, then replay in a bounded C++ PlanningScene checker against known valid and invalid controls. Compare identical sampled coordinates with and without configured fixtures using unchanged collision permissions. Run bounded IK seed and jaw-axis sweeps, reporting full validated approaches. Investigate scene-info using repeated timed reads and an independently validated entity absence protocol. Profile Python allocations alongside RSS, native allocations, node/client counts and model lifetime at clean process boundaries; RSS growth alone does not establish a leak.

Release error mean and maximum in the saved summary: 0.009485642130076478 and 0.022010420353908666 mm. Hold durations and individual cycle times remain in trials.csv; unavailable measurements are empty.

## Batch 17A C++ diagnostic and reconstructed recorded states

The C++ executable in `contact_tool` builds against installed MoveIt and reads serialized private PlanningScene messages. Saved-start control returned collision 0, distance 0.00944739 m; a private 2 m obstacle produced collision contacts with robot links and depths. This validates basic reporting, not historical-scene equivalence. The source URDF references five missing meshes under /home/yash/robot_ws; the model therefore cannot be treated as proven equivalent to the historical private model. Scene snapshots were captured by read-only GetPlanningScene and modified only in local serialized copies. The historical exact private scenes, closure ACM modifications, approach trajectories and interpolation metadata were not retained. No physical or shared scene changes occurred.

| Sample | Recorded candidate states | Changed validity with bins | Most frequent reported reconstructed pairs |
|---:|---:|---:|---|
| 10 | 8 | 0 | base_link / link_5, link_1 / link_5, base_link / link_4 |
| 12 | 7 | 0 | base_link / link_5, link_1 / link_5, base_link / link_4 |
| 14 | 27 | 0 | base_link / link_5, link_1 / link_5, base_link / link_4 |
| 17 | 18 | 0 | base_link / link_5, link_1 / link_5, base_link / link_4 |
| 18 | 18 | 0 | base_link / link_5, link_1 / link_5, base_link / link_4 |
| 19 | 24 | 0 | base_link / link_5, link_1 / link_5, base_link / link_4 |

These are individual recorded rejection states, not identical complete candidate trajectories. Zero changed validity does not establish that bins have no effect on a full trajectory or on candidate generation. The record includes the state vectors in `private_scenes_and_states.tar.gz` and per-contact depths in `state_comparisons.jsonl`. Controls 8, 13 and 16 were captured at saved start but full pickup trajectories were not generated; sample 8 versus 10 same-trajectory comparison and alternative IK/orientation tests remain outstanding. Historical joint state logs may contain closure states whose private ACM differs from the captured shared ACM. Do not treat the reconstructed pairs as historical collision causes.

Memory was checked before each independent checker pair; per-state before/after values are recorded in state_comparisons.jsonl. This bounded run does not establish whether memory grows under repeated planning.

## User-supplied hardware fidelity context

The user reports MG996R actuators at joints 1–3, MG90S at joints 4–5, and one MG90S geared gripper actuator. An independent CAD review found no major STL dimensional-scale mismatch and estimated 2.46 kg total URDF mass versus roughly 624 g for printed components and nominal servos, excluding fasteners/wiring. These are external estimates, not measurements. Reported reference stall torques are about 1.079 N·m for MG996R at 6 V and 0.177 N·m for MG90S at 4.8 V (0.216 N·m at the published 6.6 V test point). Stall torque is not a continuous-duty rating and actual servo versions and supply must be verified.

Future dynamics calibration should weigh printed parts and account for servos, wiring and fasteners; recalculate mass distribution, centers of mass and inertias; compare gravity moments with measured servo capability and suitable duty margins; audit effort and controller implementation; and model the physical single-servo gripper linkage. Do not change these parameters during Batch 17A or infer assembled mechanical travel from nominal servo rotation.

## Workspace-overlay correction and preliminary planning results

The diagnostic initially resolved `package://six_dof_robot_description/meshes/{guide_left.stl,guide_right.stl,gear_1.stl,gear_2.stl,gripper_servo_fixed.stl}` through an old `/home/yash/robot_ws/install` overlay, where the files were missing. Each is referenced by both visual and collision elements in the MoveIt URDF. Sourcing the current workspace makes all five resolve. Active MoveIt robot_description and SRDF canonicalize identically to workspace source; the live MoveIt process places the workspace overlay ahead of the stale overlay. Captured scene padding is zero and scale is one. With the corrected overlay, C++ and production Python validators agree on the valid/invalid controls and the tested sample 10 states; see `validator_comparison.json`. This is not proof that the unavailable historical private scenes were identical.

The recorded sample 8 and 10 descent trajectories were replayed in equivalent captured scenes with and without bins. Ten sample 8 descents gave 2 valid and 8 invalid in both scenes; all fourteen sample 10 descents were invalid in both. Two saved sample 8 approach trajectories passed in both scenes. Sample 10 produced no approach trajectory for these candidates because descent was rejected first. Reconstructed invalid states included base_link/link_4, base_link/link_5, link_1/link_4 and link_1/link_5 collisions; detailed C++ contacts and depths are in `trajectory_contacts.jsonl`. The current private scene explicitly disallows base_link/link_5 and link_1/link_5; no permissions were changed. These show modeled self-collisions under the reproduced model, not proof of the original historical cause.

Under current joint limits and the baseline pickup cap, independent candidate searches found at least one pickup and matching-bin carry preview for each of samples 12, 14, 17, 18 and 19. Controls 8, 13 and 16 also passed. Sample 10 had no passing candidate among seven baseline or eight 44.96-degree-cap candidates. The 44.96-degree cap produced additional pickup-and-carry previews with joint 2 above 41.96 degrees for samples 8, 16, 17 and 18. These are new simulated planning results, not physical performance or verified mechanical travel. See `reproduce_*`, `cap45_reproduce_*`, `carry_*` and `cap45_carry_*` records.

The five source URDF arm position/velocity limits match between MoveIt and Gazebo variants; joint 1 effort is 1.0 versus 10.0. MoveIt YAML sets max velocity 0.5 rad/s and acceleration 1.0 rad/s² for all five. The robot-state-publisher arm joint origins, axes and limits match the Gazebo source variant; the live Gazebo world export does not include an expanded robot model. Source-to-SDF conversion preserves those Gazebo arm limits. The user confirms the limits were manually approximated and are not verified physical limits. `joint_limit_audit.json` contains candidate margins. A stricter private audit sampled 44 hypothetical out-of-original-range joint configurations: when SRDF pairs marked Never were checked, finger_1/link_5 contact appeared in all 44; determine whether this is expected before interpreting it as unsafe or changing permissions. It does not exhaust the expanded ranges.

The C++ diagnostic caps total contacts at 100 and 10 per pair. The stricter Never-pair audit may therefore omit additional pairs once the cap is reached; `finger_1`/`link_5` is an observed contact, not necessarily the only previously disabled pair that contacts. The default candidate retries in trials 14 and 17–19 produced three identical aggregate reason strings each; exact historical candidate sequences were not retained, so this supports investigating deterministic repetition but does not prove every attempted trajectory was identical.

## Completed bounded private-model comparisons

Baseline used joint 2 cap 41.96°. Configuration A used 44.96° within the existing +45° URDF bound. B used J2 −30° to +60°; C used J4 ±60° with the baseline J2 cap; D combined B and C. B/C/D used separately instantiated temporary URDF robot models. Their collision geometry and SRDF stayed unchanged, but the shared plan-only MoveGroup transit service still enforced the original production robot model, so these runs cannot establish feasibility of a full out-of-original-range transit. No tested passing pickup had a saved arm waypoint outside the original bounds (32 passing B/C/D candidate plans checked; interpolation between waypoints is not covered by this particular bounds check).

The unmodified runtime Preview.pickup reconstruction passed positions 8, 12, 13, 14, 16, 17, 18 and 19; position 10 again failed descent. Earlier Batch 16 failures for 14 and 17–19 had three identical aggregate reason strings; exact old candidates were not retained. New successful previews do not alter original outcomes or establish why earlier searches failed.

All 112 saved baseline descent trajectories were replayed against both fixture scenes. They had identical validity in each scene: 20 passed both and 92 failed both. C++ contact reports for 184 invalid scene/state combinations are in `all_trajectory_contacts.jsonl`; none reported missing mesh errors. This is a bounded sampled result. Both saved sample 8 approach trajectories passed under both scenes. For sample 10 candidate 1, a separate attempt to plan transit to the colliding descent start returned `Transit failed validation: MoveIt found no transit path`; no valid approach was obtained.

Sample 10 default candidate 1 used yaw −0.23384165 rad, grasp IK [0.515960, 0.611329, 0.927392, 0.319783, 0.600666] rad. Its first invalid descent check had [0.607117, 0.584529, 0.954192, 0.228626, 0.915546] rad, with base_link/link_5 contact depth 0.000307098 m among contacts. Actual interpolation uses cubic/quintic controller-style polynomials sampled at intervals no greater than 20 ms. See `default10_contacts.jsonl`, captured grasp JSON, serialized scene/trajectory archive, and `RESULTS.md`.

A separate wider search used yaw offsets 0, ±10, ±20, ±25, ±35, ±45 and ±60 degrees, up to seven deterministic seeds, and deduplicated IK configurations within 0.02 rad. Only two balanced candidates per rejected sample qualified for full task_pick validation in this sampled search. Samples 17 and 18 each had one passing candidate; samples 10, 12, 14 and 19 had none in this particular search. Earlier baseline searches found and carry-validated other configurations for 12, 14, 17, 18 and 19. This sparse search is not an exhaustive proof of infeasibility.

Recommended production work: first save exact planning scenes, ACM, collision-object identities, candidate seeds and controller-interpolated trajectories on rejection; expose C++ collision contacts in a read-only private diagnostic. Investigate why successive runtime retries produce the same candidate and reason before changing search or physical geometry. Consider testing a diversified, deduplicated candidate ordering under existing constraints and evaluate the 41.96° software cap separately after mechanical travel is measured. Do not change SRDF Never pairs based on this experiment. Establish physical link travel and servo capability before using hypothetical ranges. The requested later dynamics calibration should independently measure part/servo/fastener/wiring masses, centers of mass and inertias, validate gravity moments and duty-safe actuator margin, and audit the physical single-servo gripper.

Memory monitoring remained active for planning and replay; the minimum recorded available system memory in `planning_memory.jsonl.gz` was 1606 MiB. This is not evidence of a leak. The original Batch 16 stop and 19 trial records were not modified.
