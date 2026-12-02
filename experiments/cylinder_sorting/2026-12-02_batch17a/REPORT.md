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
