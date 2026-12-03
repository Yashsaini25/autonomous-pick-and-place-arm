# Batch 17D: bounded memory investigation

Batch 17B and 17C remain closed with their recorded limitations. No robot or gripper motion, live scene mutation, Batch 16 continuation, or historical-stop acknowledgement occurred. All profiles used private scenes and the existing production planner, with the existing 1.5 GiB warning, 1 GiB mandatory stop, independent memory watcher and four-boundary sustained-growth detection. Sample 8 was used as a previously passing planning position.

## Observations

| Fresh process and workload | Post-cleanup RSS MiB by pass | PSS MiB by pass | Observation |
|---|---|---|---|
| Reconstruct model/private scene only, Python tracing enabled | 166.43, 166.43, 166.48, 166.54 | 127.41, 127.42, 127.46, 127.52 | Essentially flat after first initialization. |
| Reconstruct model and execute full pickup and carry planning each pass | 184.46, 197.45, 208.07, 220.56 | 142.80, 155.79, 166.42, 178.91 | Existing detector fired after three consecutive increases above 10 MiB. |
| Reuse one model for four complete pickup and carry planning passes | 183.68, 183.70, 183.71, 183.72 | 142.03, 142.04, 142.06, 142.06 | Stable in this bounded test. |
| Reconstruct model and execute full planning, separate process, Python tracing | 190.60, 205.34 | 148.94, 163.68 | RSS increased 14.74 MiB while traced Python live allocations fell from 8.08 to 7.96 MB. |

The last comparison points toward memory outside Python's traced live allocations or allocator retention, but `tracemalloc` does not account for all native ROS, MoveIt, NumPy or allocator memory. It does not identify a specific native owner or prove a leak. Planning plus reconstruction causes measurable repeated retained growth in this workload; model construction alone does not, and model reuse avoided that growth in four measured passes. No unbounded accumulation or specific cleanup defect was demonstrated, so no speculative production fix was made.

In the Python-traced planning process, post-cleanup counts of `ActionClient`, `Future`, `RobotTrajectory` and `JointTrajectory` were 1, 1, 2 and 2 at both boundaries; Python-tracked `Preview` and `PlanningScene` counts were zero. File descriptors stayed at 27 and native thread count at 18. These counts cannot establish native object lifetime. Peak system memory consumption and all relevant process snapshots are in the independently written `.memory.jsonl` files; the lowest available memory across profiling boundary measurements was approximately 2,620 MiB.

For the four rebuilt-model planning runs, mean inclusive measured times were 0.14 s model/scene construction, 1.60 s instrumented IK solves, 12.58 s descent, 3.91 s transit, 7.19 s carry and 42.62 s interpolation/collision validation. These hooks are nested and overlap; they must not be added together. Total per-pass wall time was 43.7–49.2 s. Execution-time figures do not apply because no trajectory was executed.

## Recycling and scene communication

After diagnostic processes exited, two fresh read-only runner reconnections verified the same active unique cylinder, fixture poses, saved start, open gripper, terminal arm/gripper goal status, active controllers and no attachment. Their RSS at comparable boundaries was 179.89 and 181.28 MiB; each reported 49 file descriptors and no child processes. The simulator process inspection showed one Gazebo and one MoveIt server and no remaining profiler or boundary process. ROS graph node sets were the same at both checks. This supports process-exit containment in this small test, not proof of long-run stability, absence of all outstanding server-side requests, or a leak fix.

The first independent reconnection encountered a Gazebo `/world/empty/scene/info` timeout in `Backend.verify_gazebo`; its preceding scene-name read had succeeded. This was a read-only request, and no failed request was interpreted as proof of absence. Two subsequent independent boundary checks succeeded using bounded readback polling. This is a new intermittent failure after the 30/30 low-load lifecycle test and confirms that result did not eliminate the historical reliability issue. Exact timestamps inside the first failed request were not instrumented; the request's existing timeout is 4 s. See `boundary_failures.jsonl` and `boundary_readbacks.jsonl`.

## Pilot decision

Batch 17E was **not started**. The continuation condition prohibiting repeated abnormal growth inside a fresh process was not met: one fresh process crossed the existing sustained-growth detector, and a second fresh process reproduced a 14.74 MiB increase in two rebuilt-model planning passes. Model reuse and process recycling are promising containment evidence but do not establish the native cause or prove that an integrated trial cannot reproduce the problem. A separate scene-info timeout also occurred. The diagnostic growth stop and the closed Batch 16 historical stop remain recorded; neither was cleared to start motion. No automatic recovery was used.

Before a future pilot, isolate which native allocation or retained resource grows when a new model is used for full collision-checked planning, validate a specific fix or explicitly authorize a revised continuation criterion, and repeat fresh-process boundary and scene communication checks. Do not infer absence of objects from a missing pose or failed scene-info response.

All measurements are saved incrementally in `profile.jsonl`, per-session memory logs, boundary records, and the scripts in this directory. RSS/PSS include native memory and are not Python-heap measurements.

## Approved continuation: production model reuse

The user explicitly authorized Batch 17E despite the preserved historical growth event, subject to the revised RSS policy. The production pickup preview now caches only the robot collision model per runner. Every preview re-reads the live planning scene, rechecks canonical active robot descriptions against the source, invalidates the cache if their fingerprint changes, and builds kinematics from the fresh state. No scene, collision object, robot state, attachment or allowed-collision matrix is cached. Mock tests verified cache reuse, description mismatch rejection and invalidation; a private-scene mutation control verified the next preview recovered the real object set, ACM, state and attachment list.

A bounded production-path comparison produced fully validated pickup-and-carry plans at previously passing samples 8, 14 and 16 with the same robot model object, and post-cleanup RSS of 183.04, 183.13 and 183.15 MiB. The final fingerprinted implementation separately passed the scene-refresh control and a full sample-8 plan (183.93 MiB). The three-position run started before the final fingerprint refinement; its reuse behavior is unchanged, while the final implementation's fingerprint invalidation has separate mock coverage. Fresh stationary reconnect passed afterwards. This supports the selected containment strategy; it does not identify or fix the original native-memory mechanism.
