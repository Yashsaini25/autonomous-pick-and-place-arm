## 2026-12-02 — Batch 17A bounded planning and model audit

Motion-free reconstructions and planning tests completed for samples 8, 10, 12, 13, 14, 16, 17, 18 and 19. Workspace overlay fixed the five missing diagnostic mesh URIs; active MoveIt URDF/SRDF match source canonically and sampled C++/Python validator results agree. One hundred twelve saved descent trajectories had unchanged collision validity with and without bins. Sample 10 remained rejected; exact current private scene, trajectory, invalid joints and C++ contacts were captured. Baseline alternatives for 12, 14, 17, 18, 19 and controls 8, 13, 16 passed pickup and matching-bin carry previews. These are new planning-only reconstructions, not historical or physical success claims. See Batch 17A `REPORT.md`, `RESULTS.md`, `MODEL_AND_LIMITS.md` and evidence archive.

A 44.96° joint 2 pickup cap (within existing +45° URDF limit) produced additional pickup-and-carry previews for samples 8, 16, 17 and 18. Hypothetical B/C/D ranges were sampled with isolated robot models; MoveGroup transit retained original bounds and all passing B/C/D plans had saved arm waypoints within those bounds. Approximate user-entered limits remain mechanically unverified. The private stricter audit observed finger_1/link_5 contact at sampled expanded states when the SRDF Never exclusion was checked; expected linkage geometry versus interference is unresolved. Do not change live robot descriptions, SRDF, collision permissions, physics or controllers from these results.

User supplied external CAD/servo mass and torque estimates; they are recorded as unverified context in Batch 17A REPORT. A separate later dynamics-calibration study is recommended, with measured masses/inertias, servo duty capability and single-servo gripper linkage; no calibration was performed here. The requested external review package is `/home/yash/robot_arm_review.zip`; raw Gazebo world export cannot provide a fully expanded robot model. Batch 16 remains closed at 19 attempts, sample 20 unattempted, and its historical memory stop remains unchanged. No physical or simulated robot motion was commanded in Batch 17A.

## 2026-12-02 — Batch 16 closed; Batch 17A started

Batch 16 is officially closed at 19 attempts; sample 20 UNATTEMPTED. The historical memory-growth stop remains. A preliminary evaluation and code-path comparison is in `experiments/cylinder_sorting/2026-12-02_batch17a/REPORT.md`. Exact collision diagnostics, private reproductions and alternative planning experiments remain outstanding; do not represent their causes as established. No motion was commanded.

## 2026-12-02 — Batch 16: samples 16–19, memory-growth hold

Commit `1995b3f` was already on `origin/main` and the approved push returned up-to-date. The explicit manual recovery removed sample 15's exact instance and prepared the original seeded sample 16 while preserving six automatic recoveries. The approved cumulative limit was changed to 11 in both runner and boundary gate; focused logic and reset tests passed. Sample 16 completed the entire protocol. Samples 17, 18 and 19 each exhausted three private pickup-planning attempts and were ABORTED before motion. Their automatic recoveries prepared successive samples; the cumulative counter is now nine. No previous trial was repeated.

After sample 19, the sustained-growth guard stopped before sample 20: runner post-cleanup RSS was 223.2, 234.6, 246.5 and 258.6 MiB at samples 16–19, with one thread, 37 file descriptors, no child processes and approximately 121,700 tracked objects at each boundary. A previous fresh session also rose approximately 221 to 243 MiB over samples 13–15. This is repeated RSS growth, not proof of a leak; the previously approved containment rule requires pause when abnormal growth persists across fresh sessions. Sample 20 is prepared but unattempted. Do not clear the stop or start it without addressing that hold and authorization.

The transport probe `transport_probe.json` compared three stationary queries: Gazebo scene-info succeeded twice and timed out once at 4 s, while scene graph returned three times and pose subscriptions positively observed the object three times. This supports intermittent scene-info service or transport failure but does not identify discovery, execution, or callback cause. Three positive graph observations do not establish safe absence semantics; graph was not substituted for independent absence readback. Bounded polling reduces exposure but does not prove the problem fixed. No simulator restart was needed for the successful reconciliations in this continuation.

Installed MoveIt C++ `PlanningScene::checkCollision`/`getCollidingPairs` and `Contact` headers support pair names, body types and depth; `GetStateValidity` also returns contact information, but uses a shared planning scene. Historical private scenes, including their exact allowed collision matrices and candidate object configurations, were not retained, so a query against the current shared scene cannot establish historical pairs. Python contact conversion remains broken in recorded cases. A minimal private-scene C++ reproduction requires capturing/reconstructing and verifying the complete private scene first. Sample 10/14 candidate checks involved 40 mm descent (and 14 closure); sample 12 failed a later free-space pregrasp validation after pre-close, before the arm goal. Evidence does not identify actual collision pairs or prove a common collision cause.

Nineteen attempted: complete protocol 7/19 (Wilson 95% 19.1–59.0%); physical success 11/11 determinate (74.1–100%); 0 FAILED, 12 ABORTED, 8 unknown physical outcomes. Sample 20 green `sorting_cylinder_20261129_020_8c80ddf2edc8427c815666e6c1eae789` is seated at (-0.061780, 0.136968, 0.049999) m; Gazebo and MoveIt agree. Last status: arm saved-start error 0.000343 rad, gripper open, controllers active, no attachments, fixtures synchronized, approximately 2491 MiB available. See `progress.json`, `trials.csv`, `summary.json`, trial traces, `boundary_diagnostics.jsonl` and `trial15_recovery.jsonl`.

## 2026-12-02 — Batch 16: samples 11–15 and recovery limit

Commit `72a6099` was pushed. Sample 10 planning was reconstructed without motion: the sampled/measured XYZ was (0.090716823, 0.114463780, 0.049999426) m, and the private 40 mm descent again rejected candidate joint states. The original trajectory and grasp orientation were not retained. Reconstruction logs joint states and check indices, but the installed MoveIt Python binding raises a conversion error for contact details; collision pair, penetration depth and cause remain unknown. A rejected candidate is not evidence of physical contact. See `trial10_reconstruction.json` and `trial10_reconstructed_collision.jsonl`. Gazebo and shared MoveIt poses agreed at investigation time.

Reset 7 timed out on initial independent Gazebo scene-info readback before removal; reset 9 timed out on a final Gazebo scene-info readback after confirmed removal and MoveIt reconciliation. Original records lack request/response times and executor state. Sample 11 supplied new trace evidence: its old entity removal response was confirmed in 1 ms, independent absence took 0.51 s, MoveIt removal was confirmed in 93 ms, and sample 12 spawn response was confirmed in 1.8 ms followed by independent presence in 0.51 s. The subsequent independent Gazebo scene-info request timed out before MoveIt add. The service uses a 4 s transport wait; exact cause and callback state are unknown. Separate Gazebo transport nodes and bounded polling now cover this verification; a logging serialization defect introduced during the change was fixed and tested. Sample 13 successfully completed a production reset afterwards; intermittent communication timeouts remain a reliability issue.

Sample 11 physically succeeded but was ABORTED on reset. Its confirmed sample 12 spawn was independently reconciled using automatic recovery 4. Sample 12 ABORTED after pre-close because its planned approach failed collision validation before an arm trajectory was sent; recovery 5 opened the gripper under checks and prepared sample 13. Sample 13 SUCCESS through reset. Sample 14 ABORTED after three planning-only attempts rejected descent/closure candidates; automatic recovery 6 prepared sample 15. The runner had already entered sample 15 planning when the sixth recovery was consumed; it was interrupted before motion to enforce the user limit and recorded ABORTED. No sample was repeated. A guard now stops before starting the next sample when recovery count reaches six, and interruption reasons cannot be empty.

15 attempted: complete protocol 6/15 (Wilson 95% 19.8–64.3%); physical success 10/10 determinate (72.2–100%) and 10/15 of all attempts (41.7–84.8%); 0 FAILED, 9 ABORTED, 5 physical outcomes unknown. Sample 15's abort was caused by the operator interruption described above. See `trials.csv`, `summary.json`, individual trial traces and recovery files. Six automatic recoveries used; no further recovery or trial is authorized under this limit. Sample 16 is next unattempted; sample 15's cylinder remains present and must be safely reconciled before any subsequent trial.

Independent stop readback: active controllers, arm within 0.000336 rad of saved start, gripper open, no attached objects, fixtures and cylinder synchronized between Gazebo and MoveIt, approximately 2493 MiB available. Sample 15 red cylinder `sorting_cylinder_20261129_015_07d4b572e81d4d07aa157a5d55d79339` at (-0.004739, 0.143360, 0.049999) m. No physical hardware used. The runner's RSS at sample 13/14/15 boundaries was approximately 221/231/243 MiB; this is observed growth, not proof of a leak. Focused reset, feedback, recovery-limit, memory and cancellation tests passed.

## 2026-12-02 — Batch 16 continuation: sample 10 stopped during planning

Commit `2110c11` was verified and pushed to `origin/main`. The production reset now uses durable, unique per-instance cylinder identities and independently reconciles Gazebo and MoveIt. A controlled stationary test confirmed that a request targeting the retired `sorting_cylinder` name did not remove a differently named test cylinder; it did not reproduce the historical timeout. The test objects were removed. Two no-motion runner boundary/reconnection checks preserved sample 6, seed, identity generation and recovery count. Focused reset, identity, session, grasp-monitor, memory and cancellation tests passed. Sample 8 completed a live sort and reset with a unique identity; the runner then reconnected at a checked boundary. Repeated Gazebo scene-info readback timeouts affected resets 7 and 9; bounded polling and separate transport nodes were added. The cause of those timeouts is not established.

Evaluation records retain samples 1–10. Sample 6 aborted before motion due to a protobuf timestamp field error, fixed and checked with live pose feedback. Samples 7 and 9 physically sorted successfully but aborted at reset readback. Sample 8 succeeded through reset. Sample 10 aborted before motion: `OneCycle.prepare` calls `Preview.pickup`, which rejected the 40 mm descent because its private collision check failed (`experiments/cylinder_sorting/2026-11-27_plan_only/cylinder_preview.py`); the available record does not identify a collision pair or establish physical contact. Trial 5 remains ABORTED with physical SUCCESS. Automatic recoveries after 6, 7 and 9 used all three authorized recoveries. No trial was repeated.

Ten attempted: complete protocol 5/10 (Wilson 95% 23.7–76.3%); 0 FAILED, 5 ABORTED. Physical sorting was verified successful in 8/8 determinate cases (Wilson 95% 67.6–100%); two physical outcomes are unknown. See `summary.json`, `trials.csv`, individual trial records and recovery logs. Sample 11 is next unattempted, but the evaluation is stopped and must not automatically recover beyond the batch limit. Further action requires review and authorization for a safe recovery plan; do not rerun sample 10. A restart was not needed for name isolation and would not establish the cause of this planning rejection.

Independent status at stop: headless Gazebo and MoveIt agree; active arm, gripper and joint-state controllers; no attached objects; open gripper; arm maximum saved-start error 0.000366 rad; available memory approximately 2455 MiB. The green sample 10 cylinder remains seated at (0.090717, 0.114464, 0.049999) m with identity `sorting_cylinder_20261129_010_8f56fe6ee29a43f2a825433a7f9bbf77`. Fixtures match between scenes. Trial 10 recorded runner RSS 112.4 to 206.7 MiB during planning, Gazebo 195.2 MiB and MoveIt 174.8 MiB; this is not proof of a leak. Sample 8 runner post-cleanup RSS was 219.0 MiB. Three automatic recoveries are exhausted. No simulator restart, grasp-parameter change, or physical attachment was performed.

# Project status

Read this file when resuming the project in a fresh session. Before each
authorized push, update the verified results, the remaining work, and the
next step. Use Git history for the full list of changes.

## Current goal

Build a simulated autonomous sorting demo. The arm picks upright colored
cylinders from sampled positions and places them at color-matched
destinations. The archived cube studies remain the reference for the
collision and contact methods. The cube alignment-guide proposal is on hold.

## Batch 16 qualifying success and evaluation, 2026-12-02

Continuation: `ce1e9ac` was pushed. Gazebo Sim 10's UserCommands
implementation resolves a remove message through `entityFromMsg`, which
uses the supplied entity ID or the exact scoped name and entity type. The
old request was name-addressed, so a distinct model name is isolated from
that request. Source: https://raw.githubusercontent.com/gazebosim/gz-sim/gz-sim10/src/systems/user_commands/UserCommands.cc
and https://raw.githubusercontent.com/gazebosim/gz-sim/gz-sim10/src/Util.cc.
The installed simulator is Sim 10; this is upstream branch inspection, not
a test of a delayed request against the installed binary.

A durable unique-name allocator with permanently retired identities was
added and mock-tested. Instance identity is now passed into the temporary
cycle's pose subscription, collision references and pickup preview; status
recognizes unique names. This work is incomplete: production spawn and reset,
identity-ledger integration, runner recycling and their live verification
remain outstanding. A fail-closed gate prevents qualification or evaluation
from starting, and `respawn_next` is intentionally disabled until the reset
is implemented. Sample 6 has not been spawned; progress remains unchanged.

Continuation: `accb005` was pushed. A fresh check found the arm open and
within 0.000355 rad of saved start, all controllers active, and fixtures
unchanged. Gazebo independently reported no cylinder; MoveIt still had its
stale collision object. A no-motion reconciliation removed that MoveIt object
with a confirmed response and verified both scenes empty. Evidence is in
`trial5_reconciliation.json`. Sample 6 has not been spawned. Trial 5 remains
ABORTED, with a separately verified physical success; summary now reports
five physical successes from five determinate outcomes, versus four complete
protocol successes from five attempts.

The old removal request was name-addressed and timed out. Its terminal state
was not recorded, so an absence readback alone does not demonstrate that a
late name-addressed removal cannot affect a newly spawned cylinder. The
new reconciliation primitives are mock-tested but are not integrated into
the production reset path, and the safe runner restart procedure has not
been validated. Do not spawn sample 6 or resume until these points are
resolved. Lightweight memory review found repeated model/scene construction
and callback-reference cycles as possible contributors, not a demonstrated
leak. Feedback cleanup now breaks those references and new boundary counters
are implemented; their effect has not been tested across live trials.

The evaluation stopped after five attempts: four SUCCESS and one ABORTED,
with zero automatic recoveries. Trial 5 physically lifted, carried, and
settled its blue cylinder in the correct bin and returned home, but the
subsequent Gazebo cylinder-remove request did not receive confirmation, so
the runner recorded ABORTED rather than SUCCESS. Independent status showed
the cylinder absent in Gazebo but still present in MoveIt, all fixed fixtures
matching, no attachments, open gripper, active controllers and arm 0.000355
rad from saved start. `progress.json` is stopped with sample 6 next. Do not
repeat sample 5 or resume before scene reconciliation and memory review.

Runner RSS at the five trial boundaries was 219.0, 241.3, 254.3, 266.4 and
279.6 MiB: sustained growth despite available memory remaining above 2.3 GiB.
The configured growth detector required 15 MiB at each boundary and missed
this pattern. An attempted interrupt during trial 5 planning arrived after
the process had already stopped on reset; no signal was delivered. The
detector has since been adjusted to 10 MiB at each of three consecutive
boundaries; this change is mock-tested, not live-validated. Hold evaluation
and investigate growth before another trial.

The qualifying cycle succeeded for red seeded sample 1: closure stabilized,
the cylinder rose 5.002 mm and 24.987 mm total, settled in the correct red
bin, and the arm returned and reset the cylinder. The saved-start error was
0.000363 rad. Available memory stayed at or above 2447 MiB, and the runner
RSS stabilized near 216 MiB after initialization. Qualifying elapsed wall time
was 342.5 s, including a 123.7 s hold. See the Batch 16 JSON, synchronized
JSONL and memory records. The qualifying cycle is not an evaluation trial.

The approved 20-trial evaluation started after successful qualification
and a fresh scene readback; see `progress.json`, `trials.csv` and the
individual attempt records. It has a three-recovery cap and initially
required RSS growth of at least 15 MiB at each of three boundaries to pause.
The sampled watchdog logs system
memory, swap and process RSS; 1.5 GiB warns, 1 GiB stops. One clean
end-to-end cylinder startup has been demonstrated; no further startup test
is required for this batch. New work needs approval before push.

## Batch 16 startup and memory work, 2026-12-02

Previous-boot kernel logs show a global OOM at 23:47:05 on December 1;
swap was exhausted and two Python processes had about 2.4 and 1.7 GiB
resident. The killed commands and cause of allocation growth are unknown.
The current VM has 5386 MiB RAM and 4095 MiB swap. The active simulator
is headless; the desktop and coding agent remain running. No duplicate
simulator was found. The Batch 15 qualifying memory log declined from
2414.5 to 2255.3 MiB available; it does not establish long-term growth.

The first controlled startup stopped before scene changes because an
independent ROS graph cache did not yet show MoveIt despite a successful
scene-service response. The service check was corrected; a separate scene
restore then verified all objects, and the checked return finished within
0.000997 rad of saved start with 0.009064 rad peak tracking. After a clean
shutdown, the second plain startup completed headlessly with table, three
bins and red sample 1 in matching Gazebo and MoveIt poses. No cube objects
or attachments remained; all controllers were active. Available memory
was 2850 MiB before the second startup and 2468 MiB at status afterward.
A second checked return finished within 0.000920 rad with 0.009062 rad peak
tracking. The qualifying sorting cycle and evaluation have not run.
Wrapper validation and investigation of planning memory remain outstanding.

## Batch 16 preliminary audit, 2026-12-01

The operator reported a VM crash and Gazebo restart, explaining the cube
scene. The latest read-only Gazebo and MoveIt snapshot agreed on cube and
support positions, with no sorting objects or attachments, active
controllers, an open gripper, and arm error 0.000900 rad from saved start.
No Batch 16 motion or scene reset was commanded. Batch 16 is approved for
simulation after the requested wrapper validation. That validation remains
incomplete: the available Batch 15 record lacks a synchronized closure
trace, and the pre-existing Batch 16 wrapper has stabilization, recovery
accounting and trial-recording checks still to complete. See
`experiments/cylinder_sorting/2026-12-01_batch16/AUDIT.md`. User approval
is required before pushing the Batch 16 commit.

## Read-only state check, 2026-12-01 18:24–18:25 UTC

Two `scripts/status.sh` checks reported Gazebo and MoveIt reachable, all
three controllers active, arm saved-start error 0.000900 rad, and gripper
joints near zero (open). Gazebo reported the original cube and its two
supports at their configured cube-scene positions. This differs from the
Batch 15 stop state below; the cause is unknown, and the old Batch 16
`state.json` is not a live reading. No motion or scene reset was commanded.
The Batch 15 closure-guard stop still requires a reviewed recovery and
approval before motion or reset; the qualifying cycle and 20-trial batch
remain unstarted.

## Latest state: Batch 15 qualifying closure stopped, 2026-12-01

The user-approved correction uses 0.06 rad for pre-contact/free gripper
tracking, 0.01 rad after the 23 mm closure switch, and the specified
0.10 rad/0.002 rad stall test. Arm tracking remains at 0.02 rad. Recovery
opened the gripper (peak 0.03099 rad) and returned the arm to saved start
within 0.000302 rad. The escaped cylinder was moving at approximately
0.083 m/s before deletion. A fresh red sample 1 was spawned and confirmed
at (-0.017195747, 0.139312161, 0.049999170) m in both Gazebo and MoveIt.

The fresh qualifying cycle completed pre-close, transit and descent; the
descent peak arm tracking error was 0.003054 rad. Closure reached the
23 mm switch at a measured 22.681 mm and was cancelled when gripper
tracking error reached 0.014545 rad, above the user-specified post-switch
0.01 rad limit. Cancellation was confirmed. No lift or batch trial was
performed. The 23 mm switch is above the nominal 20 mm object diameter,
so the stricter limit became active before nominal cylinder contact;
the recorded lag may explain the trip but does not prove its cause.

Last status: arm at descent, 0.972570 rad from saved start; gripper
partially closed; cylinder at its sample-1 pick pose; fixed objects at
their configured poses; all three controllers active. Minimum sampled
available memory during the qualifying attempt was 2255.3 MiB. Do not
assume these observations remain current after a restart. The contact
guard trip is not one of the listed automatic recovery cases; hold still
and seek a reviewed recovery without loosening the guard.

The feedback thread, stale-sample logging, 10-second stationary wait,
gripper guards, opening-settle check, and basic incremental summary logic
have mock coverage. The full automatic-recovery and 20-trial runner have
not been live validated. In particular, an unverified recovery must not
be treated as completed. See `experiments/cylinder_sorting/2026-12-01_batch15/`.

## Previous state: Batch 14 recovery interrupted, 2026-12-01

The user approved recovery, reset, wrapper work, and a fresh cycle. The
closed gripper matched the prior empty-closure joint target within
3.1e-11 rad; the reconstructed gap at the recorded pick orientation was
19.706 mm. Gazebo and MoveIt fixture poses matched the configured poses.
The current state was collision-free in a private scene with the stale
cylinder omitted. The opening and an OMPL return passed dry validation.

During the actual opening, the wrapper cancelled the goal after a gripper
tracking error of 0.020439 rad exceeded its 0.02 rad guard. Cancellation
was confirmed. No arm return or cylinder reset was commanded. A later
status read showed the arm still 1.112974 rad from saved start, the
gripper partially open, all controllers active, and the cylinder far away
at (-176.319886, 143.024819, 0.010000) m. No arm tracking error or
controller error was reported. This was a gripper guard trip, not one of
the user-listed automatic recovery cases; hold still pending review. Do
not silently relax the wrapper guard. See
`experiments/cylinder_sorting/2026-12-01_batch14/` for the preflight and
recovery records. No fresh cycle or sorting trials were started.

The 10-second escaped-cylinder trace gave maximum speed 0.090121 m/s
using Gazebo simulation timestamps (wall-time sampling gives a noisy
0.140442 m/s peak). The stale-feedback stop record was written at about
15:30:12 local; at 15:42:36 the cylinder was still near the held pose,
and by 16:40:49 it was on the ground, giving an approximate hold of at
least 12 minutes and an escape by roughly 71 minutes after the stop.
Long-duration creep under gravity/contact is plausible but unproven.
Recorded 0.10, 0.14 and 0.48 mm readings indicate increasing sampled
drift, but do not prove monotonic motion between samples.

## Previous state: Batch 13 stopped, 2026-12-01

The cylinder escaped its grasp and was last observed moving on the ground
outside the bins. No Batch 13 motion was commanded. The requested stop
condition applies: do not resume the cycle, reset the scene, or start the
20-trial batch without a new recovery plan and approval. See the Batch 13
section below and `HANDOFF.md`; all live-state observations can go stale.

## Previous state: Batch 12 carry precheck stop, 2026-12-01

Commit `685b47e` was pushed. The user changed the 0.1 mm rule to apply to
fixed fixtures and permitted up to 0.5 mm XY drift of the held cylinder
from its closure-end pose before the first lift. The held closure gate
passed: jaw gap 19.905609 mm stable over 0.702 s, maximum final gripper
joint error 0.002245 rad, and XY drift 0.479915 mm. Immediately before
the lift, fresh readback measured 0.480785 mm XY drift, within 0.5 mm.
Fixed fixtures remained within their 0.1 mm checks.

The resumed cycle lifted the cylinder 4.996653 mm in its first lift and
24.982757 mm total. Peak arm tracking errors were 0.001236 and 0.002361 rad.
A private carry preview passed, but before sending the carry goal the live
attachment monitor saw arm feedback older than 1 s and stopped. No carry
goal was sent. Blocking private planning may have delayed callback servicing,
but the record does not establish the cause of the stale feedback. All three
controllers were active in the later status read.

The robot remains still at carry height, with the gripper closed and arm
1.112974 rad from saved start. Gazebo later read the cylinder at
(−0.016967570, 0.138842681, 0.074983838) m. The shared MoveIt scene still
has the cylinder at its pick pose (−0.017195747, 0.139312161, 0.049999426)
m and no attached object; the carry attachment was private to the preview.
Do not send motion before a checked recovery or reconciliation. The cycle
did not reach release, return or reset, so no 20-trial batch, defaults, or
post-batch real-arm layout ran. Minimum sampled available memory was
2,287 MiB during the resumed attempt. See the Batch 12 experiment folder.

## Latest state: Batch 11 held-object movement stop, 2026-12-01

Commit `e311f4f` was pushed. The user replaced the contact closure's
0.002 rad endpoint test with controller success, a 19.5–20.6 mm jaw gap
stable within 0.05 mm for 0.5 s, cylinder XY movement under 0.5 mm from
pregrasp, and ≤0.01 rad per gripper joint error. A complete temporary-wrapper
check table was printed and saved. The contact-only endpoint check was
corrected; free-space and opening tolerances were not loosened. The wrapper
also gained a conservative 4 mm live FK attachment deviation stop during
carry, because the inherited wrapper only checked the cylinder at the end
of carry. Mocked closure boundaries, carry guard and free-space settling
tests passed without commands.

The read-only held-state gate measured the arm at the recorded descent
endpoint, all controllers active, and gripper joints near the prior held
readback. The cylinder was initially (−0.017246433, 0.139212613,
0.050013855) m, 0.097946 mm from the supplied held pose. During private
preparation, a subsequent independent readback exceeded the 0.1 mm
held-pose movement limit, so the gate stopped before closure verification
or any commanded motion. A fresh readback was (−0.017239944, 0.139203221,
0.050013862) m, 0.108945 mm from the supplied pose. The arm remains at
descent, 0.972570 rad from saved start; the gripper remains closed and all
controllers are active. No lift, carry, return, reset or batch ran. Keep
the robot still and review the measured cylinder drift before recovery.
After the user requested continuation, a further read-only 10 s trace
recorded 101 samples: the cylinder moved 0.001643 mm from first to last
sample and ended at (−0.017222031, 0.139177294, 0.050013876) m, 0.139655 mm
from the supplied held pose. No command was sent. The 0.1 mm stop remains
in force; this trace does not establish why the cylinder drifted.

## Latest state: Batch 10 closure endpoint stop, 2026-12-01

The user accepted the reconstructed pregrasp as the reference for Batch 9
and authorized recovery. Commit `2d3878a` was pushed. Before motion, private
trajectory replays passed for pre-close, transit, descent, closure, both
lifts, carry, release, 40 mm retreat and OMPL return; the reset schema and
next-pose saved-start collision check passed without a service request.
Mocked settling tests found a timeout overshoot and missing endpoint data on
pre-execution validation failure. The temporary wrapper was corrected and
the delayed-settle, 5.000 s timeout, and validation-failure record tests
passed. The separately dry-planned recovery opening, vertical retreat and
return also passed without motion.

The approved recovery opened the gripper, rose 40 mm, and returned to saved
start. Peak tracking errors were 0.001060, 0.008072 and 0.011270 rad; the
saved-start error was 0.000274 rad. The single cycle then completed
pre-close, pregrasp, and descent. Pregrasp settled for 0.5 s within 0.002 rad
after 0.611 s; its final maximum endpoint error was 0.000008928 rad and FK
position error 0.001775 mm. Peak errors were 0.001059, 0.012437 and
0.003048 rad respectively. Closure's 23 mm switch occurred at 22.764 mm;
peak error was 0.034430 rad under the permitted pre-switch monitor and the
controller reported success. Its immediate endpoint check measured gripper
joint 2 at −0.002096509 rad relative to the target, outside 0.002 rad. The
wrapper stopped before the first lift. The complete six-joint endpoint error
vector and phase trace are in `cycle.json`.

Read-only status after the stop showed all three controllers active, the arm
at descent 0.972570 rad from saved start, and the gripper closed around the
cylinder (joint positions approximately −0.838, +0.836, −0.820, +0.836,
+0.837, −0.831 rad). Gazebo cylinder position was (−0.017278, 0.139305,
0.050006) m; it had not been lifted. Keep everything still. No carry,
release, reset, 20-trial batch, default change, or post-batch layout study
was run. Minimum available memory was 2,297.6 MiB in recovery and 2,300.3
MiB in the cycle. See the Batch 10 experiment folder.

## Latest state: Batch 9 pregrasp evidence, 2026-12-01

Commit `e7330ef` was pushed. A read-only 10 s, 10 Hz arm trace recorded
101 samples. The arm was stationary to numerical precision. The current
controller reference was constant and matched measured joints to about
2e-11 rad, but the Batch 8 wrapper did not save the actual executed
pregrasp endpoint. The current controller reference could be a hold
reference, so it cannot establish the original endpoint error or when
that error first fell below 0.002 rad.

A new private pickup reconstruction, not proven identical to the executed
goal, gave a maximum joint difference of 0.000708223 rad and grasp_contact
position difference of 0.100741 mm. The five measured-minus-reconstructed
errors were −0.000149324, −0.000261651, −0.000300904, −0.000492889,
and +0.000708223 rad at both ends of the trace. This is evidence the arm is
now still near a reconstructed target; it does not distinguish a settling
delay from a steady offset relative to the missing executed target. The new
preview's minimum combined transit/descent clearance was effectively zero
(7.45e-8 mm); it is not the original descent's recorded clearance.

A temporary Batch 9 cycle wrapper was updated to save target and per-joint
endpoint errors, poll free-space settling at 0.1 s until 0.002 rad holds for
0.5 s, and stop after 5 s with the samples and FK error. It compiled, but
was not run. The original target uncertainty prevents establishing the
user's explicit 10 s endpoint condition. The robot remains still at
pregrasp; no recovery or cycle was run. See the Batch 9 experiment folder.

## Latest state: Batch 8 cycle stop, 2026-12-01

Commit `ff9af52` was pushed. The user accepted the previously observed
green +X 10 mm drop as contained. The blue center drop settled for at least
2 s within 0.05 mm at (−0.141421356, 0.141421356, 0.035999149) m, on the
floor and centered inside the bin. Its set_pose reply was unconfirmed
after 5.096 s. No wall approach appeared in sampled poses; vertical bounce
could not be resolved. Other green and blue off-center cases were skipped
as requested. The cylinder was returned to its seeded pick pose: Gazebo
(−0.017195747, 0.139312161, 0.049999170) m and MoveIt
(−0.017195747, 0.139312161, 0.049999426) m. That reset reply was unconfirmed
after 5.005 s but the first 0.5 s poll matched within 0.000831 mm.

The approved checked home return revalidated its exact 1.245 s path, with
0.010000 rad maximum waypoint step and peak tracking error 0.009066 rad;
it finished within 0.000983 rad of saved start. Joint 1 planned and live
feedback were guarded against the 1° limit. The single cycle then completed
0.025 rad pre-close (peak 0.001062 rad) and free-space pregrasp (peak
0.012423 rad). The controller reported success, but the immediate scene
feedback was outside the wrapper's 0.002 rad endpoint tolerance, so it
stopped before descent. The exact endpoint difference was not recorded.
No pickup, lift, carry, release, or reset occurred. The 20-trial batch,
default changes, and post-batch real-arm layout analysis were not run.

The latest read-only status shows all controllers active, arm 0.986769 rad
from saved start, gripper at the 0.025 rad pre-close, and the cylinder at
its seeded pick pose. Bin/table poses remained at their configured positions.
MoveIt reported the stopped current state valid with no contacts.
Keep the robot still; review the endpoint feedback and make a separately
authorized recovery before any further motion. Minimum sampled available
memory was 2,311.1 MiB during the cycle. See the Batch 8 experiment folder.

## Latest state: Batch 7 stop, 2026-12-01

Commit `8a74ab4` was pushed. The cylinder reset to the seeded pick pose
returned an unconfirmed reply after 5.011 s. The first 0.5 s poll matched
within 0.000831 mm; Gazebo and MoveIt measured (−0.017195747, 0.139312161,
0.049999170) m and (−0.017195747, 0.139312161, 0.049999426) m respectively.
All controllers were active.

The first remaining drop, green +X 10 mm, returned unconfirmed after 5.006 s.
Independent readback was polled every 0.5 s for 20 s but did not match the
requested release pose (0.145229616, 0.036234666, 0.061000000) m within
0.1 mm. The cylinder had fallen and settled at z = 0.035999149 m, about
25.001 mm below the requested release height. The explicit polling rule
therefore stopped the test. Read-only status subsequently showed Gazebo's
cylinder in the green bin and MoveIt's at the seeded pick pose; controllers
remain active, the arm is 0.099930 rad from saved start, and the gripper is
open. Keep the scene still. No home, cycle, 20-trial batch, default change,
or post-batch real-arm layout analysis followed. No new drop case is counted.

The earlier Batch 5 and 6 unconfirmed drop requests eventually placed the
cylinder at the green offset, but neither retained evidence that the 0.061 m
release pose would have matched during the new 20 s polling window. Since the
object can settle before a timed-out reply, neither earlier stop can be
shown to have been avoided by the new rule. The Batch 7 reset did demonstrate
that polling can verify an unconfirmed reply when the target is stable.

## Latest state: Batch 6 stop, 2026-12-01

Commit `dd9a603` was pushed. The cylinder was reconciled to its seeded pick
pose: Gazebo measured (−0.017195747, 0.139312161, 0.049999170) m and
MoveIt (−0.017195747, 0.139312161, 0.049999426) m. That set_pose reply
was confirmed and all three controllers were active.

Joint 1 URDF limits are ±1.5708 rad (±90.00021°). In combined private
previews from the seeded pickup, red, green, and blue release joint 1
angles were −85.36505°, +66.34902°, and −76.23401°, with nearest-limit
margins 4.63516°, 23.65119°, and 13.76620°. Seeded pick and carry angles
were −11.73968° and −12.01781°, margins 78.26053° and 77.98240°.
All 60 sampled pickup positions passed; the minimum recorded descent
margin was 47.58901° and carry/lift margin was 47.14631°, both at 155 mm,
120°. Sampled results cannot bound every point of the continuous region.

The first remaining drop case, green +10 mm, returned an unconfirmed
set_pose reply. Independent readback still showed the cylinder at the pick
pose, 192.686 mm from the requested release pose, so the explicit 0.1 mm
rule stopped the test. A later status read found the cylinder in the green
bin at (0.145230, 0.036235, 0.035999) m: the request took effect after the
first readback. MoveIt still contains the pick-pose cylinder. The recorded
request did not produce a drop trajectory, so it is not a passed test.
The arm remains 0.099930 rad from saved start, the gripper is open, and
controllers are active. Hold still; do not run home, cycle, or batch before
reconciling the scenes and reviewing the delayed request behavior. No new
drop was completed; the earlier six passed records remain available.

## Latest state: Batch 5 continuation, 2026-12-01

The corrected per-joint restore guard was committed and pushed as `1f2f40c`.
The private 0° bin analysis evaluated 198,011 compatible triples among 190
eligible full-preview sites. It selected red (145 mm, 160°), green (140 mm,
15°), and blue (200 mm, 135°), minimizing the maximum absolute joint 2
release moment at 1.044373 N·m. All three full-layout carry/opening
previews and all three seeded-pickup release previews passed. Table gaps
are 30.691, 24.428, and 17.017 mm; saved-arm clearance bounds are 42.891,
40.859, and 90.469 mm; bin gaps are 201.485, 21.828, and 209.625 mm.
The layout YAML was updated to these sites and 0° yaw.

All 60 sampled pickup positions passed private pickup previews. Maximum
absolute URDF gravity moments over that grid were 0.912745 N·m at joint 2
and 0.046473 N·m at joint 3 at descent, and 0.837917 and 0.070819 N·m
at carry. These are sampled model estimates; the continuous region and the
physical arm's masses are not established by the data. During the sweep,
the minimum logged available memory was 2,331.7 MiB.

The registered stop command removed stale entries and exited successfully.
Headless cylinder startup restored all five objects with independent Gazebo
and MoveIt pose readbacks within 0.1 mm; saved start was collision-free.
The guard passed: zero reported arm drift, maximum gripper drift 0.000250362
rad, and unchanged active controllers. Startup initialized the arm at zero,
0.099930 rad from saved start.

The cylinder-only drop test completed five red-bin drops and one green-bin
center drop; all six settled inside, with no wall approach in pose samples.
Gazebo did not confirm the subsequent green +10 mm `set_pose` request, so
the test stopped. A later read-only status showed the request did take
effect: the cylinder is in the green bin at (0.145230, 0.036235, 0.035999)
m. MoveIt still has the pick-pose cylinder, since restore/sync did not run.
All controllers are active; the arm remains 0.099930 rad from saved start,
and the gripper is open. Keep the scene still and reconcile Gazebo/MoveIt
before any motion or further drops. No home, pick cycle, or default changes
were attempted. See the Batch 5 continuation experiment folder for records.

## Batch 5 stop point (2026-11-30)

Batch 4 commit `11cbe2a` was pushed to `origin/main`. `scripts/stop_sim.sh`
was edited so a registered PID that is gone or has a different start time
is reported as stale and removed from the manifest instead of causing an
error because a process-group number happens to exist. The fix has not yet
been exercised against the live scene.

The approved read-only idle trace sampled `/joint_states` at 10 Hz for 60 s,
with 600 samples and a maximum message age of 13.4 ms. Excursion is the
maximum absolute difference from the first sample:

| Joint | Maximum idle excursion (rad) |
|---|---:|
| `joint_1` | 1.98e-17 |
| `joint_2` | 1.21e-16 |
| `joint_3` | 2.69e-16 |
| `joint_4` | 6.39e-15 |
| `joint_5` | 5.81e-17 |
| `gripper_joint_1` | 0.000164427 |
| `gripper_joint_2` | 4.13e-14 |
| `gripper_joint_3` | 0.000228258 |
| `gripper_joint_4` | 3.89e-14 |
| `gripper_guide_left_joint` | 1.10e-14 |
| `gripper_guide_right_joint` | 0.000281601 |

The three noisy gripper joints are at their upper limits when open. The
0.000100 rad guard is exceeded by gripper joints 1 and 3 and the right
guide. The explicit 0.000200 rad idle stop threshold is exceeded by joint 3
and the right guide. Per the approved stop rule, the gripper threshold was
not changed (the proposed 5× maximum would be 0.001408 rad before its cap),
and Batch 5 stopped before site selection, YAML edits, restart, drop test,
or motion. The cylinder scene was left idle and unchanged. The trace is in
`experiments/cylinder_sorting/2026-11-30_batch5/idle_joint_trace.csv`.

An earlier valid saved-start status check measured arm error 0.000866 rad.
Its open-gripper readings, in order `gripper_joint_1`, `gripper_joint_2`,
`gripper_joint_3`, `gripper_joint_4`, left guide, right guide, were
−0.000093221, −4.95e-11, −0.000086189, −4.86e-11, −1.75e-11, and
−0.000015521 rad. A prior checked return is recorded with 0.000817 rad
saved-start error and a largest absolute open-gripper reading of 0.000195
rad; its per-joint vector was not preserved in that project note.

## Latest state (2026-11-30, Batch 4)

The headless cylinder startup spawned and synchronized the pick table, red
and green bins, and seeded red cylinder. Gazebo and MoveIt returned matching
poses and MoveIt found the saved start collision-free. Startup then stopped
at the unchanged 0.000100 rad per-joint no-drift guard: the arm was unchanged,
but three near-open gripper joints shifted by 0.000103925–0.000112720 rad.
Controller states remained active and unchanged. Per the stop rule, no drop
test or arm cycle followed. The scene remains live; the last status read
shows 0.099930 rad saved-start arm error because a fresh simulator start
initialized the arm at zero, and all gripper joints remain near zero/open.
The cylinder scene did not pass the clean-start condition, so the YAML sites,
startup defaults, status output, and README commands were not changed.

The Batch 4 private map contains 891 unique points over radii 100–230 mm and
azimuths 0–160°: 506 reused Batch 3 points and 385 newly evaluated points.
It records 349 complete preview passes, 495 table-footprint overlaps, 26
release IK failures, 21 carry/opening validation failures, and no pickup-cap
only failures. The CSV has per-point IK, residual, joint 2, clearance, cap,
and reason fields; the heatmap is beside it in the batch folder. Static
URDF gravity moments were recovered for all 190 sites that passed the full
preview and map clearance filters. The best alternative pair after checking
the actual −10° bin yaw is (140 mm, 5°) and (145 mm, 155°); their bin gap is
205.289 mm, table gaps are 43.052 and 23.134 mm, and saved-start arm
clearances are 40.781 and 45.625 mm. Their sum of absolute joint 2 and 3
moments is 1.7593 N·m, versus 2.3339 N·m for the current red/green sites.
An exact-clearance three-bin example also fits: (150 mm, 0°), (160 mm,
155°), and (190 mm, 30°). The map previews the release postures at its
recorded bin yaw; alternate-yaw carry paths were not re-previewed. See
`experiments/cylinder_sorting/2026-11-30_batch4_extended/` for the raw map,
CSV, heatmap, moment table, clearance checks, and memory logs.

During Batch 4's approved live restart, the independent Gazebo/MoveIt pose
checks passed at 0.1 mm tolerance. The restore guard reported arm joint
deltas of zero, gripper joint deltas of +0.000112720 (joint 1), +0.000109557
(joint 3), and +0.000103925 rad (right guide); all other reported deltas
were effectively zero. The threshold is 0.0001000 rad per joint. Controller
state maps were identical. Final readback poses were: table
(0.011752, 0.134328, 0.020000) m, yaw 85°; red bin
(0.140059, 0.037529, 0) m, yaw −10°; green bin
(0.172022, 0.120451, 0) m, yaw −10°; cylinder
(−0.017196, 0.139312, 0.049999) m, yaw 0°. No objects were dropped and no
motion was run. A previous stop attempt reported an unverified stale
robot-stack process-group entry; process inspection found the old PIDs gone.
The new session is currently running and should be inspected with
`scripts/status.sh` before any further operation.

The earlier restore transcript was stamped 2026-11-30 12:19:06 UTC
(17:49:06 IST); the current kernel boot began at 17:57:41 IST, 8 min 35 s
later. The post-reboot startup log confirms that the then-current scene was
the default cube. The restore's `/tmp` log was removed by the VM restart,
and its saved transcript contains only a generic joint/controller guard
message, so that earlier run's changed joint, before/after values, and
controller delta cannot be recovered. Its in-call object readbacks matched
and MoveIt reported the saved start collision-free. The current bin sites
are at least 40 mm from the saved arm; object contact with the arm is
therefore unlikely. A simulator stall remains possible but is not evidenced
by the available log. The previous-boot journal query found no OOM killer
or memory-cgroup kill record (only `systemd-oomd.socket` starting). At the
diagnostic sample the VM had 5,386.7 MiB total RAM, 4 GiB swap with about
11 MiB in use, and about 2.4 GiB available. The largest process RSS values
were Ptyxis 556 MiB, GNOME Shell 449 MiB, Codex 330 MiB, Gazebo 195 MiB,
and MoveIt 173 MiB. Absence of a journal record cannot rule out an event
whose journal was lost during the crash.

For reference, the earlier Batch 2 placement map had 21 full previews in
506 points (384 table overlaps, 66 upright IK failures, 35 descent
failures). Thirteen passing sites met individual geometry and arm rules,
but the maximum compatible set was one. Its red site was (170 mm, 20°),
at world (159.748, 58.143) mm, with 85 mm pick-region distance and a
72.891 mm saved-arm clearance lower bound. The old destination intersected
the reduced table by 3.019 mm. The table is 60.319 × 197.809 × 40 mm,
centered at (11.752, 134.328, 20) mm, yaw 85°. The seeded sampler's
repeatability, membership and 30,000-draw distribution checks passed. The
restore dry run and script dry runs passed; the Batch 2 live cylinder step
was skipped because a second validated basket site did not yet exist.

## Working in Gazebo

- The project uses ROS 2 Lyrical, Gazebo, MoveIt 2, and ros2_control. The
  MoveIt planning group is `arm` and its tool frame is `grasp_contact`.
- The saved pick approaches a 20 mm cube on a 40 mm high support, descends
  40 mm, closes the gripper, and lifts the cube 5 mm plus another 20 mm.
- The reset lowers the cube to its 5 mm release height, opens the gripper,
  synchronizes the settled Gazebo pose to MoveIt, retreats to pre-grasp, and
  plans the return to the saved initial joints.
- The saved pick expects the cube center near
  `(0.0704614, 0.1410042, 0.0500000)` m in `world`, within 0.30 mm.
  It also expects the saved initial arm pose and an open gripper.

## Verified results

- The saved Gazebo pick and reset completed an uninterrupted run with the
  faster pre-grasp transit, faster return, and endpoint settling checks.
  The cube rose about 25 mm and settled about 0.165 mm from the saved center.
- The measured pick planner reads the Gazebo cube pose, plans transit with
  MoveIt, and checks descent, closing, and both lifts in a private collision
  scene. A collision-free preview does not establish that the fingers will
  hold. The runner uses measured cube travel before continuing past 5 mm.
- The yaw experiments recorded three completed full lifts at −2° and −2.5°
  cube yaw. A 0° trial slipped. The −4° Batch 2 trial stopped during the
  extra lift at the support footprint check, with the cube still held.
  The preview grid produced jaw yaws from −3.00° to −1.52° at the saved
  center. These trials do not establish a continuous success window.
  See [the yaw sweep report](experiments/yaw_sweep/summary.md).
- The active model and forward kinematics show that joint 5 rotates about
  the modeled jaw axis. With joints 1–4 fixed, it moves the offset tool point
  and changes the tool approach without steering the jaw axis itself.

## Current simulator state and recovery

After the VM restart, Gazebo contained the arm and ground. The arm and
gripper controllers and joint state broadcaster were active. The arm
was at zero and the gripper was open. The three archived scene objects
were restored and independently verified in Gazebo. The cube settled at
`(0.070461393, 0.141004210, 0.049999421)` m with yaw −2.500000°.
The arm remained at zero, up to 0.09993 rad from the saved pick's start.

MoveIt was brought up with the standard `move_group.launch.py` and
`allow_trajectory_execution:=false`. The `/move_group` node appeared and
`/get_planning_scene` responded. Independent readback found 0.000 mm
position difference and matching orientations between Gazebo and MoveIt
for the cube and both supports. The shared scene also contains the
standard 100 × 100 × 0.1 m ground box, centered at z = −0.05 m with its
top at z = 0. The restore command now syncs this ground using the same
definition as the private checks and prints it in `--dry-run` output.

| Collision object | World XYZ (m) | Yaw |
| --- | --- | --- |
| `ground_plane` | `(0.0, 0.0, -0.05)` | 0° |
| `pick_cube_01` | `(0.070461393, 0.141004210, 0.049999421)` | −2.500000° |
| `pick_cube_support_01` | `(0.070461393, 0.141004210, 0.020000000)` | 0° |
| `place_cube_support_01` | `(0.135000000, 0.070000000, 0.020000000)` | 0° |

The measured-pick preview succeeded from live joint feedback. It reported
stage durations of 10.136 s for transit, 18.0 s for descent, 4.0 s for
closure, 8.0 s for initial lift, and 18.0 s for extra lift. The separate
saved-runner start comparison failed its 0.002 rad tolerance by measuring
a maximum error of 0.099929667 rad. The measured planner accepts the live
start, and the saved runner still requires the saved start pose.

The approved arm-only return used the 14-waypoint, 1.249 s trajectory with
a 0.010000 rad maximum joint step. Immediately before sending it, all 81
sampled states passed against the cube, both supports, and the standard
ground in a private collision scene. The direct `FollowJointTrajectory`
goal on `/arm_controller/follow_joint_trajectory` succeeded with code 0.
MoveIt execution stayed disabled. Maximum controller tracking error was
0.009130 rad across 39 feedback samples, below the 0.02 rad stop limit.

Fresh arm joint feedback was `(0.099474007, 0.059120262, -0.060592113,
-0.000228381, 0.001573180)` rad, within 0.000662 rad of the saved start.
This passed the 0.002 rad joint tolerance. The gripper stayed open. Gazebo
reported 0.000 mm maximum position displacement for each of the three
objects and matching final orientations. No stop condition occurred.

After the shared ground was added, MoveIt reported `valid=True` and no
contacts for the exact saved start and the live start. The saved runner's
read-only start check passed. The measured-pick plan-only preview also
passed in the shared scene, with stage durations of 13.498, 18, 4, 8,
and 18 s for transit, descent, close, first lift, and extra lift.

The single approved saved cycle completed pre-grasp and descent, with
maximum tracking errors of 0.009424 and 0.003001 rad. During closure,
`gripper_joint_1` reached 0.020317 rad of tracking error, exceeding the
0.02 rad stop limit. The gripper controller acknowledged cancellation
and returned `CANCELED`. The 5 mm lift, 20 mm lift, and reset never
started. Minimum available memory was 2,247 MiB.

At the end of the stopped pick, the arm was at the descent endpoint and
the gripper was partly closed. Subsequent held joint positions were
`(-0.092577, 0.092577, -0.090596, 0.092398, 0.092485, -0.091824)` rad
for gripper joints 1–4 and the left and right guide joints, respectively.
The modeled finger-to-cube gaps were 15.287 and 17.849 mm. This supports
a pre-contact tracking excursion. No contact timestamp was recorded.

The yaw-sweep records contain four full-lift passes. The placement study
contains five successful full lifts, including a trial that stopped
before transfer. The records contain no closure tracking time series
for these trials, so a historical peak range and outlier comparison
cannot be calculated. The single Batch 3 joint-1 reading was from a
settled hold before the batch trials, with absolute error 1.13e-8 rad.

Approved recovery opened the gripper with peak tracking error 0.003941
rad and no observable arm change. The checked reverse of the saved
descent then raised the tool 39.992 mm with peak arm tracking error
0.002995 rad. Its sampled tool path deviated 0.007631 mm laterally.
The cube moved 0.000 mm during both steps and remained at the pose in
the table. The return was stopped before sending a trajectory. MoveIt
returned `99999` after `ValidateSolution` found a `finger_2` collision
with the cube at state 41 of 110 in the candidate path.

The arm remains at pre-grasp, with the gripper open and a maximum saved
start joint error of 1.016164 rad. The shared collision check reports
`valid=True` with no contacts for the actual pose. The saved runner's
read-only check reports `Arm is not at the validated initial pose`.

Five repeat OMPL/RRTConnect requests from pre-grasp passed MoveIt
validation. None reproduced the earlier `99999`. Two plan-only staged
returns also passed sampled collision checks with the open gripper. The
40 mm additional vertical retreat followed by OMPL took 22.247 s and
had 23.237 mm minimum modeled finger–cube clearance. A +20° joint-1 turn
at pre-grasp height followed by OMPL took 17.404 s and had 13.979 mm
clearance. Both had 0.010000 rad maximum joint steps. Neither ran.

The no-contact gripper test at pre-grasp verified at least 23.237 mm
of modeled finger clearance throughout the saved 4.0 s closure profile.
Joint 1 crossed the diagnostic 0.05 rad limit at 0.850 s of controller
simulation time. Cancellation was acknowledged, and the last sample
recorded 0.051739 rad at 0.860 s. The right guide also reached 0.051318
rad at that sample. The excursion occurred without finger–cube contact.
The arm remained at pre-grasp and the cube moved 0.000 mm. Reopening
was skipped, leaving the gripper partly closed with a maximum absolute
joint position of 0.039292 rad. The final whole-robot state was valid
with no contacts. The closure rule and tolerances were unchanged.

The [100 Hz diagnostic trace](experiments/yaw_sweep/2026-11-24_gripper_no_contact/gripper_controller_trace.csv)
contains commanded and measured positions and errors for all six gripper
joints. Gazebo ran at 0.706 times wall speed over the 30.4 s baseline,
0.740 during return planning, and 0.708 during the recorded closure.

All six joints lagged the closure command in that trace. The signed error
was negative for joints 1 and 3 and the right guide, and positive for
joints 2 and 4 and the left guide, above the numerical noise floor.
Joint 1 and the right guide were still near zero position at the 0.850 s
stop, while their targets had moved about 0.05 rad. Their tracking errors
were still growing. Joint 3 peaked at 0.679 s and was already recovering.
The active URDF and controller independently position-command all six
joints. The four-bar code couples their targets through one software
closure parameter. The observed error grouping does not follow that
mapping. [Closure error plot](experiments/yaw_sweep/2026-11-24_gripper_reopen_and_return/closure_error.svg)

The approved reopen completed with the arm stationary and no measured
cube displacement. Peak absolute tracking error was 0.001674 rad
across the six joints in the synchronized controller trace. The new
[reopen trace](experiments/yaw_sweep/2026-11-24_gripper_reopen_and_return/gripper_reopen_trace.csv)
contains 408 motion-phase samples at approximately 100 Hz in simulation.

The approved staged return then executed both exact trajectories after
independent sampled validation with the gripper open. The 40 mm vertical
segment used 221 waypoints over 11.000 s and peaked at 0.007420 rad tracking
error. The OMPL segment used 114 waypoints over 11.244 s and peaked at
0.009190 rad. The two segments passed 1,109 and 732 sampled checks with
23.237 mm minimum modeled finger–cube clearance across the combined path.
The arm finished within 0.001056 rad of the saved joints. The gripper was
open, and the saved runner's read-only start check passed. The cube and
both supports retained their poses, with 0.000 mm position change.

The MoveIt log confirms that each of the five earlier successful direct
replans called `ValidateSolution` after time parameterization. This is the
same adapter that rejected the earlier candidate when it found the cube
and `finger_2` in collision at state 41 of 110. The upstream cause of
that colliding waypoint is undetermined.

Two approved no-contact full closures and reopens completed with the arm
stationary at the saved start. MoveIt found no closed-state contacts.
Minimum modeled finger clearance from the scene was about 140 mm over
the sampled closure profile. The active URDF gives all six gripper joints
the same effort and velocity limits, damping, and zero friction. Gazebo's
position gain is 0.1 and generates a velocity setpoint, so actual drive
torque cannot be calculated from position error alone.

Peak closure error across the joints was 0.035828 rad in run 1 and
0.035337 rad in run 2. Both runs reached the 0.002 rad target band at
about 3.90 s and stayed there through the closed hold. The jaw gap settled
from 55.381 mm open to 19.784 mm closed. In both runs, `finger_2` reached
90% of its own travel about 0.033 s earlier and traveled about 3.52 mm
farther than `finger_1`. The resulting midpoint shift toward `finger_1`
was 1.759 mm, about 0.30 mm larger than the earlier projected cube offset
at the interrupted grasp pose. Both runs ended with the gripper open and
no measured movement of the cube, supports, or ground. See the
[joint and pad traces](experiments/yaw_sweep/2026-11-24_full_gripper_closure/README.md).

The next saved pre-grasp transit completed, with peak tracking error
0.009245 rad and zero measured cube displacement. The jaw axis at the
saved start is nearly vertical, at 169.411° to down. At pre-grasp it is
nearly horizontal, at 90.002°. The open finger longitudinal axis changes
from 81.600° to 101.052° to down. No live Gazebo contact topic or service
was advertised for the fingers.

The pre-grasp no-contact closure had 23.237 mm minimum modeled
finger–cube clearance in the shared scene. Joint 1 reached 0.302089 rad
tracking error at 1.722 s and the controller acknowledged cancellation.
Joint 1 and the right guide stayed near zero despite the moving
commands. At 0.850 s they had about four times the tracking error seen
at the saved start. The final measured jaw gap was 49.930 mm and the
midpoint shifted 1.962 mm toward `finger_1`. See the
[comparison plot and traces](experiments/yaw_sweep/2026-11-24_pregrasp_gripper_repeat/README.md).

No reopen, repeat, or staged return followed the stop. The arm remains
at pre-grasp with the gripper partly closed and is 1.016164 rad from
the saved start at the farthest joint. MoveIt reported a valid current
state with no contacts, and the saved runner's read-only start check
reported `Gripper must be open before running the sequence`. The cube,
supports, and ground did not move.

The live URDF and SRDF and the published Gazebo TF description matched
the `df0694c` inputs and historical launch substitutions. The expanded
Gazebo SDF matched the tracked joint limits, collision geometry, and
gripper pivots within 0.284 µm of declared position. The running physics
step was 1.000 ms. No old live robot SDF or direct pre-crash step
measurement was retained. Gazebo disables internal robot self-collision.
No pair among the 32 disabled in MoveIt was enabled in Gazebo. Joint 1
and the right guide remained at their zero upper limits after the abort.
The [model audit](experiments/yaw_sweep/2026-11-24_model_audit_and_recovery/README.md)
includes the field-level SDF differences and the full collision-pair list.

The approved reopen left the arm stationary and moved no scene object.
Joint 1 and the right guide were already at their open targets. Peak
tracking error on the moving joints was 0.011483 rad. Both stages of the
40 mm rise and OMPL return passed exact-trajectory validation before
being sent. Peak tracking errors were 0.007459 and 0.009205 rad. The arm
finished within 0.001474 rad of the saved start and the read-only start
check passed. The gripper is open. Gazebo reported unchanged cube and
support positions and orientations.

The no-contact posture bisection closed successfully at 50% and 75%
of the saved transit's joint-space arc length. The right guide stalled
from the open position at 87.5% and 81.25%, with errors of 0.102180
and 0.101702 rad in magnitude while remaining at numerical zero. The
gripper reopened and the arm reset after each trial. At the first
stalling pose (87.5%), a 0.025 rad pre-close at the saved start allowed
both joint 1 and the right guide to complete closure. A repeat from
fully open at pre-grasp stalled both joints. All tests were clear of
the cube. The paired 87.5% result implicates starting aperture at that
posture. The recorded states do not identify the actual DART constraint
or actuator forces. [Traces, jaw plot, and validation results](experiments/yaw_sweep/2026-11-24_gripper_stall_bisection/README.md)

The final 40 mm retreat and OMPL return passed exact-trajectory
validation with the gripper open. Peak arm tracking errors were
0.007476 and 0.009292 rad. The maximum final error from the saved start
was 0.000931 rad, and the saved runner's read-only start check passed.
The gripper was open within 0.000157 rad. The cube and supports retained
their Gazebo positions and orientations.

The next aperture-offset batch stopped at its read-only clearance gate.
Commanding joints 1 and 3 and the right guide to −0.01 rad in the model,
with the other three held at zero, reduced the projected open jaw gap
from 55.395 mm to 54.668 mm. At pre-grasp the exact box distances from
the two fingers to the cube were 27.935 and 30.559 mm at the offset.
At 81.25% of the saved transit, `finger_2` was only 14.216 mm from the
cube, below the approved 15 mm cutoff. The fully open clearance there
was 14.449 mm. Both offset configurations were collision-free in
MoveIt. Across 101 sampled configurations of the modeled offset closure
at pre-grasp, minimum exact box clearance was 23.238 mm.

The static URDF gravity moments at open pre-grasp, in joint-coordinate
order 1, 2, 3, 4, left guide, right guide, were +1.674, −1.628,
+0.407, −0.469, −0.106, and +0.112 mN·m. Gravity pointed toward the
limit on the open side for all six. Joints 1, 3, and the right guide
were at the upper limit, and the other three were 0.01 rad above their
lower limits. Joint 3 tracked in the earlier stalled closures even
though gravity pushed it toward the same type of limit.

No goals were sent. The arm remained within 0.000889 rad of the saved
start, the read-only runner check passed, and Gazebo read back unchanged
cube and support poses. The four requested runs produced no new
tracking or pad measurements.

The rerun used the approved 5 mm clearance cutoff. At pre-grasp,
the −0.01 rad command left joints 1 and 3 and the right guide at
numerical zero. Joint 1 stalled at −0.100619 rad tracking error.
The gripper reopened, and the other two identical pre-grasp trials
were skipped. An intermediate reverse-transit goal was rejected
before motion because of nonzero final waypoint velocity. Its
corrected zero-velocity endpoint passed validation and the reset
completed.

The single coordinated 0.025 rad fallback was established at the
saved start and held on the way to pre-grasp. It closed cleanly,
with 0.034635 rad peak tracking error and a 19.784 mm final jaw gap,
then reopened. At 81.25% transit, joints 1 and 3 reached −0.01 rad
but the right guide stayed at zero and stalled at −0.102180 rad.
It reopened successfully. The minimum checked finger–cube clearance
across the diagnostics was 14.216 mm. No scene object moved.
[Synchronized traces, peak errors by joint, and pad geometry](experiments/yaw_sweep/2026-11-24_gripper_open_offset/README.md)

From 81.25%, both the 40 mm rise and OMPL return passed revalidation
with the gripper open. Peak arm tracking errors were 0.005534 and
0.009322 rad. The arm finished within 0.000896 rad of the saved start
and the gripper was open within 0.000106 rad. The saved runner's
read-only start check passed. Gazebo verified unchanged positions and
orientations for the cube and both supports.

One approved saved pick and reset completed with the coordinated
0.025 rad pre-close and the temporary 0.06 rad gripper monitor.
The monitor switched over at a 22.960 mm gap with the cube stationary.
The first detectable cube motion and first modeled finger–cube box
overlap occurred at a 20.056 mm gap. Peak gripper tracking error
was 0.034519 rad before first cube movement and 0.003199 rad from
then through the extra lift. The 0.06 rad limit would not have
tripped under load in this cycle.

Gazebo measured 5.021 mm cube rise after the first lift and
25.013 mm total after the extra lift. Yaw after the extra lift was
−1.545°, up 0.955° from the initial yaw. After the saved reset,
the cube was 0.09844 mm from the saved center at −2.689° yaw, a
−0.189° change from the starting yaw. Both supports retained their
poses. The arm returned within 0.001157 rad of the saved start, the
gripper was open, and the saved runner's read-only start check
passed. Peak arm tracking error for the whole cycle was 0.009208 rad.
[Synchronized closure and lift traces](experiments/yaw_sweep/2026-11-24_first_monitored_saved_pick/README.md)

The ten-cycle jitter schedule was fixed before the open-gripper pilot.
The saved pickup rejected eight target poses, including cycle 1, in
read-only checks on copies of the live scene. Its 0.300 mm fixed-center
gate conflicts with the prescribed XY corner offsets. No Gazebo pose
request, jittered pick, or place was attempted. There are no observed
success rates, placement errors, or physical pass/fail boundary.

The open-gripper pilot completed at the requested 2× scaling. Peak
arm tracking errors for the pre-grasp transit, 40 mm retreat and
OMPL return were 0.009277, 0.014900 and 0.017795 rad. The return
exceeded the 0.015 rad pilot threshold, so the selected batch speed
is 1.5×. There were zero pilot replans. The arm returned within
0.001073 rad of the saved start, the read-only start check passed,
and the cube and supports retained their Gazebo poses.
[Fixed schedule, start checks, and pilot metrics](experiments/yaw_sweep/2026-11-24_jitter_batch_preflight/README.md)

The approved measured-pose preview passed for cycle 1 of the fixed
jitter schedule at −0.98 mm X, −0.97 mm Y, and −3.48° yaw. Gazebo
confirmed the `set_pose` request and independent readback verified it.
The 1.5× pre-grasp peaked at 0.012822 rad. The monitor switched at a
22.916 mm jaw gap with the cube stationary. Peak gripper tracking
error was 0.034605 rad before first cube motion and 0.002716 rad
afterward through the stop. The first measured lift passed at
4.999 mm.

The batch stopped before the extra lift because the temporary
wrapper passed the position-only trajectory to a spline check that
expects velocities. Read-only revalidation using the original
linear interpolation passed. The arm and gripper remain at the
paused lift, with the cube held 5.023 mm above its setup position
at −2.757° yaw. No full pick, place, return, or reset completed.
Cycles 2–10 did not start. Both completion counts are 0/1, with
Wilson 95% intervals of 0–79.35%. This is a wrapper stop and leaves
physical success at the cycle 1 jitter undetermined.
[Preview, traces, and stopped-state readback](experiments/yaw_sweep/2026-11-24_measured_jitter_batch/README.md)

Before the approved resume, the first held-state readback measured
0.012242 mm cube drift, 0.000550 rad peak gripper error, and numerical
zero arm drift. The repeat before motion measured 0.044469 mm cube
drift. The temporary wrapper now compares pose orientations using a
0.01° quaternion angular tolerance. Read-only validation passed for
all seven remaining operation types. All ten jittered pickup
previews passed, with modeled approach clearances from 0.486 to
15.770 mm. The saved zero-jitter approach measured 14.410 mm with
the gripper open and 14.539 mm with the pre-close.

The fixed schedule completed all ten cycles. Cycle 1 resumed between
lifts and finished without a duplicate pick. Nine of ten picks and
nine of ten pick-and-place cycles succeeded, both with Wilson 95%
intervals of 59.58–98.21%. Cycle 2 failed the measured first lift
at 0.022 mm and completed the approved seated-cube recovery and reset.
Mean and maximum successful placement XY error were 0.178 and
0.326 mm. The 23 mm switch-over worked in all cycles, with zero
tracking-limit trips. All setup and reset requests were confirmed
and independently verified.

No staged-return replan or speed fallback was needed. Six rejected
MoveIt pickup requests in cycles 3 and 10 were followed by passing
solutions. Peak accelerated-phase tracking error was 0.013361 rad.
The final saved-start check passed at 0.000775 rad maximum arm error
and 0.000216 rad maximum open-gripper error. Gazebo verified the
nominal cube pose and both support poses.
[Completed batch, clearances, readback, and per-cycle results](experiments/yaw_sweep/2026-11-24_measured_jitter_batch/README.md)

The earlier ten-cycle records show that pad angle separated the
sole failed pick in that sample. Its angle was 2.512° and all nine
successful picks were below 1.600°. The exact edge-distance bands
did not separate the runs. The failed pick was at 2.126 mm and two
passes were just below 4.200 mm. The high clearances for cycles 5
and 9 were from the preview transit routes. The executed-plan
clearances at those same poses were 10.417 and 1.313 mm. The earlier
cycle 2 switch sample showed pad-to-cube gaps of 1.164 and 1.300 mm
at a 22.862 mm jaw gap. The first cube movement coincided with
near-edge contact on the +X side in the modeled reconstruction.

The fixed follow-up reproduced the original cycle 2 failure twice.
All five attempted cases at (+0.97, +0.98) mm failed the first
lift across sampled yaws from −1.80° to −1.00°. They all selected
the −1.5° heading adjustment and near-identical vertical approaches.
The first four completed the approved recovery and reset. In case
5 the reopen and retreat succeeded, then feedback stopped during the
OMPL return and the controller acknowledged cancellation. Cases 6–8
did not start, so the position controls and the −2.20° yaw are
unmeasured. Completed-cycle pick and pick-and-place rates were both
0/4 with Wilson 95% intervals of 0–48.99%.

The arm remains at the cancellation pose, 0.099606 rad from the
saved start at the farthest joint. The gripper is open. The cube
is seated 0.084797 mm from the case 5 jittered setup.
[Prior geometry, follow-up traces, and stopped-state readback](experiments/yaw_sweep/2026-11-26_jitter_yaw_offset_followup/README.md)

The case 5 feedback cancellation followed a concurrent 2.211 s
Gazebo and 2.187 s gripper telemetry pause with only 12 and 11 ms
of simulation advance. This accounts for the wrapper's 1 s
watchdog. The initiating event is unverified. The wrapper recorded
at least 1,976 MiB available, and the journal and process checks
found no OOM, crash, or restart. A 30 s live read-only check passed.

At the positive corner, the 17-heading plan-only sweep passed
requested relative yaws +0.5°, +1°, +1.5°, and +2°. The 0° and
−1.5° requests hit the planner's joint 2 cap and failed the IK
position criterion. The +0.5° preview had 1.569° maximum pad angle
and 5.646 mm minimum finger-edge distance. It is outside the
automatic heading grid, and it did not run as a physical test.

The revalidated recovery return completed with 0.008793 rad peak
tracking error and a verified nominal cube reset. Both approved
automatic position controls completed pickup, placement, return,
and reset. At nominal XY and the opposite corner, both at −1.56°
cube yaw, the planner selected 0° relative yaw. Maximum pad angles
were 1.030° and minimum edge distances were 6.984 and 6.980 mm.
Placement XY errors were 0.061 and 0.137 mm. The final saved-start
check passed and Gazebo verified the nominal cube and both supports.
[Feedback diagnosis, heading previews, and controls](experiments/yaw_sweep/2026-11-26_corner_heading_diagnosis/README.md)

Joint 2's 41.96° cap is local pickup IK. Its URDF position range
is −0.3491 to +0.7854 rad. The 62-point read-only radial sweep
with the fixed support passed full aligned pickups at 155.5–159.5 mm
for −2.50° cube yaw and 155.5–158.0 mm for −1.56°. Outward full-pass
headroom on the sampled grid was 1.871 and 0.371 mm from the
157.629 mm saved radius. Aligned IK extended farther than the
full preview in both sweeps. Historical aligned-IK failures were
all at the positive corner, where −2.20° yaw nevertheless passed IK.

At the original failing corner, both approved +0.5° requested
relative-yaw trials lifted and placed successfully. Their achieved
relative yaw was +0.540°, maximum pad angle 1.569°, and minimum
edge distance 5.646 mm. The +1.0° trial failed the first lift at
0.178 mm with 2.018° pad angle and 2.564 mm edge distance, then
completed the seated-cube recovery and reset. Thus failure can
occur below the earlier 2.5° pad-angle benchmark.

All 7,704 action-feedback callbacks were timestamped. The longest
same-goal arm feedback gap was 0.713 s with the original 1 s
watchdog. There were no monitor trips, speed fallbacks, or return
replans. The final saved-start check passed with 0.000905 rad arm
error and the cube reset to nominal. The pick support and planner
settings were unchanged.
[Radial, load, and forced-heading results](experiments/yaw_sweep/2026-11-26_radial_and_forced_heading/README.md)

## Plan-only alignment region

The fixed-support sweep covered 273 private cube poses with radial offsets
of −3 to +3 mm in 0.5 mm steps and across offsets of −3 to +3 mm in 1 mm
steps. At yaw −2.5°, 81 of 91 points passed aligned IK and 35 passed the
full pickup preview. The counts were 55 and 35 at −1.56°, and 91 and 31 at
−4.0°. All 101 poses within the support footprint passed the full preview.
The other 172 exceeded the existing support footprint check. After the
sweep, the Gazebo poses, MoveIt collision scene and held joints passed
their stability checks. The sweep only submitted plan-only requests.

There were 31 full-preview positions in common across all three yaws. The
largest centered rectangle for each yaw and for their intersection was
3 mm radial by 2 mm across, centered at the saved XY. Its smaller half-width
was 1 mm. Requiring the aligned-IK and 1.6° pad-angle screen as well left
20 common positions and gave a 1 mm by 2 mm rectangle centered 1 mm inward
at XY `(0.070014385, 0.140109679)` m. The support was fixed for both results.

The geometry API reproduced the aligned IK recorded for all 20 historical
cases and all 62 archived radial previews. It agreed with the 17 measured
historical pick outcomes. Three scheduled cases have no measurement. The
screen agreed with 38 of 62 archived radial full previews. The 24 differences
all exceeded the support footprint. It agreed with the forced +1.0° trial's
failed lift and rejected both successful forced +0.5° trials because aligned
IK was unavailable. On the new grid, 138 screen-only passes exceeded the
support footprint and 14 full-preview passes were rejected by the screen.
[Grid, maps, geometry API and replay records](experiments/yaw_sweep/2026-11-27_alignment_region/README.md)

## Revised geometry gate

`graspable` now ranks the planner's balanced candidates that meet the
1.6° maximum pad-angle limit and clear the open, preclosed, and contact
states in a private MoveIt scene. The contact check allows only the two
intentional finger–cube contacts. `pick_site` independently returns the
saved support's footprint margin and seating result. The arm-only maps
retain collision checks against both physical supports and the ground.

The gate matched 17 of 17 measured historical outcomes, three of three
forced-heading outcomes at their recorded headings, and 62 of 62 archived
radial previews when combined with the footprint rule. Three scheduled
historical cases were unobserved. The automatic candidate set omits the
successful forced +0.5° heading at the outward corner. The combined gate
agreed with 259 of 273 full grid previews. All 14 disagreements were full
preview passes that the 1.6° cap rejected. Without the footprint rule,
24 archived radial poses and 133 grid poses overhung the support despite
passing the grasp-state gate. Unit tests and 375 replay evaluations passed
their consistency checks.

The rectangles below use sampled grid centers. Each entry gives the
center and half-widths in radial/across millimetres.

| Cube yaw | Grasp states | Grasp states and support |
|---|---|---|
| −2.5° | (−0.5, +1), ±(2.5, 2) | (0, 0), ±(1.5, 1) |
| −1.56° | (−1.5, +1), ±(1, 2) | (−1, 0), ±(0.5, 1) |
| −4.0° | (0, −1), ±(3, 2) | (0, 0), ±(1.5, 1) |
| All three | (−1, +1), ±(1.5, 1) | (−1, 0), ±(0.5, 1) |

The saved-center yaw sweep passed every half-degree sample from −5.5° to
−1.5°. At −6° the best geometry failed the open-state collision check. At
−1° and higher the pad-angle cap rejected the candidates. This gives a
sampled yaw excursion of −3° to +1° from the saved −2.5° heading. The tests
can regenerate the replay records and maps with `--report` and a fresh
output directory.

The restore command and SDF provenance are in the
[scene restore notes](experiments/yaw_sweep/2026-11-24_scene_restore/README.md).

## Cylinder sorting batch 1

The 20 mm diameter, 20 mm high cylinder retains the cube's 20 g mass
and surface parameters. Its principal inertias are 1.166667 × 10⁻⁶,
1.166667 × 10⁻⁶ and 1.000000 × 10⁻⁶ kg·m². The private table top was
at z = 40 mm. The 168.924 × 353.208 mm footprint cleared the saved
start and transit over 1,861 samples. The same table at 16× the planar
dimensions and unchanged height also cleared those samples. No horizontal
size limit was found in the tested range.

Of 506 pickup sites, 349 met the grasp IK criteria and 106 completed all
preview stages. The failures were 156 reach/yaw failures, one cap-only IK
failure at 100 mm and 20°, 229 descent failures, and 14 initial-lift
failures. The successful balanced offsets were 0.00498–0.00778 mm toward
finger 1, obtained from the finite pad–cylinder contact geometry. The
pilot's first-contact gaps were within 0.000011 mm of zero and its
minimum cylinder-to-table gap during the extra lift was 4.774 mm.

The proposed pick band is 140–155 mm in radial distance and 50–120° in
azimuth. It has 60 passing sample points over 2,703.1 mm² and a 5 mm
margin to the nearest failed sample. All 506 place sites were rejected
at the table–basket fixture check, before any carry or descent plan.
The old destination intersects the table and is 58.42 mm from the
proposed pick band. The live Gazebo and MoveIt scenes were read-only.
[Cylinder model, methods, and maps](experiments/cylinder_sorting/2026-11-27_plan_only/README.md)

## Cylinder sorting batch 2

The corrected table covers the passing pick arc plus 10 mm of padding
on each side of its rotated bounding box. It is 60.319 × 197.809 × 40 mm
at world (11.752, 134.328, 20) mm and yaw 85°. The revalidated source
pickup is at 155 mm radius and 65° azimuth. The private place preview
found 21 full passes over 506 grid points, with 384 table overlaps,
66 upright IK failures, and 35 descent failures. Some paths required a
shorter checked descent after the carry from the full 25 mm pickup lift.

Thirteen passing sites each meet the 70 mm center-to-pick-region and
40 mm basket-to-saved-arm rules. The widest passing pair is only
32.88 mm apart. The retained red candidate at (159.748, 58.143) mm
is 85.00 mm from the pick region and at least 72.89 mm from the arm.
The old destination intersects the smaller table and is only 58.42 mm
from the pick region. The live restore condition was not met. Gazebo and
MoveIt stayed on the cube scene with the three controllers active.

The new scripts support split Gazebo server and client startup, owned-PID
shutdown, read-only status, a separately invoked checked return, and
configuration-driven cylinder restore. ShellCheck and dry runs passed.
The read-only status check reported 0.000905 rad arm error at saved
start. The seeded sampler passed its repeatability, membership, and
30,000-draw distribution tests. No simulator process was started for
testing. Live startup, shutdown, cylinder restore, and controller motion
await separate tests.
[Reduced-table placement maps](experiments/cylinder_sorting/2026-11-29_place_and_startup/README.md)
[Beginner startup guide](scripts/README.md)

## VM restart and checked return on 2026-11-29

After a VM restart, the operator confirmed that `start_sim.sh` brought up
Gazebo, activated all three controllers, started MoveIt, and restored the
cube scene. Startup now prints numbered waiting messages for Gazebo, the
controllers, and MoveIt, with the failure details and recovery advice
reserved for a final timeout. ShellCheck, Bash syntax, and mocked retry
and timeout checks passed.

One approved `go_home.sh --execute` run began 0.099930 rad from saved
start with the gripper open. It revalidated the exact 1.256 s arm
trajectory with the gripper open and ran it on the existing arm controller.
Peak tracking error was 0.009131 rad, below the 0.02 rad stop threshold.
The controller reported success and the Gazebo pose monitor detected no
displacement beyond 0.1 mm. The subsequent `status.sh` check measured
0.000817 rad saved-start error against the 0.002 rad limit. The gripper
remained open, with the largest absolute joint reading at 0.000195 rad.
Gazebo and MoveIt kept the same process IDs throughout the return.

| Gazebo object | World XYZ (m) | Quaternion (x, y, z, w) |
|---|---|---|
| `pick_cube_01` | (0.070461, 0.141004, 0.049999) | (0, 0, −0.021815, 0.999762) |
| `pick_cube_support_01` | (0.070461, 0.141004, 0.020000) | (0, 0, 0, 1) |
| `place_cube_support_01` | (0.135000, 0.070000, 0.020000) | (0, 0, 0, 1) |

## Open-bin cylinder sorting batch 3

The bins use a 26 mm floor, 40 mm rim, 70 mm outside width and 5 mm
walls. They are open on top and copy the cylinder's contact surface
parameters. The final private drop map covers all 506 destination grid
points. It records 404 bin/table footprint overlaps and 102 complete
carry-and-opening previews. There are 388 positive release IK results;
zero sites are blocked only by the unchanged 42° pickup cap. CSV,
heatmap and summary are in
[the open-bin study](experiments/cylinder_sorting/2026-11-29_open_bins/README.md).

Two bins pass in the combined private layout. Red is centered at
(140.059, 37.529) mm and green at (172.022, 120.451) mm; both have −10°
yaw. Their edge gap is 17.213 mm. Table gaps are 18.041 and 24.095 mm,
and certified lower bounds on saved-arm clearance are 40.703 and
100.469 mm. Three bins cannot fit even under the relaxed center-disk
bound. The proposed floor gives modeled drops of 37.684 mm for red and
36.184 mm for green. The map is a private model and cannot establish
real drop, bounce, tracking or cycle behavior.

The approved live restore invocation reported independent Gazebo and
MoveIt readbacks for the pick table, both bins and the first red cylinder
pose, and reported a collision-free saved start. It then stopped at the
restore script's joint/controller drift guard. The subsequent read-only
status check showed the original cube scene instead. This leaves the
live scene result unresolved, so no drop test or arm cycle was run.
Current status reports all three controllers active, arm saved-start
error 0.099930 rad, and an open gripper:

| Gazebo object | World XYZ (m) | Quaternion (x, y, z, w) |
|---|---|---|
| `pick_cube_01` | (0.070461, 0.141004, 0.049999) | (0, 0, −0.021815, 0.999762) |
| `pick_cube_support_01` | (0.070461, 0.141004, 0.020000) | (0, 0, 0, 1) |
| `place_cube_support_01` | (0.135000, 0.070000, 0.020000) | (0, 0, 0, 1) |

The read-only gripper joint readings were −0.0000837, approximately 0,
−0.0000956, approximately 0, approximately 0, and −0.0000818 rad.
The scene discrepancy and arm error need investigation before live
drop or motion testing.

## Batch 13: stopped after cylinder escaped the grasp

Commit `34e31f1` was pushed to `origin/main`. No Batch 13 arm, gripper,
or cylinder motion command was sent. During read-only preparation, an
initial observation found the cylinder at approximately (-0.016829,
0.138666, 0.074945) m, still near the held pose; its 10-second motion was
0.0073 mm and its 3D displacement from the previous stop readback was
0.2282 mm. A later 10-second observation found it traveling on the
ground: (-85.913332, 69.798226, 0.010000) m at the start and
(-86.583456, 70.341006, 0.010000) m at the end. Independent
`status.sh` readback confirmed it outside the bins. The time and cause
of the escape are unknown; no carry was commanded in Batch 13. The
controller states remained active, the arm's saved-start error was
1.112974 rad, and the gripper remained closed. The table and bins
reported their expected positions. The cylinder-outside-bin stop
condition applies: hold still and do not run the cycle or batch.

The preceding stale feedback arose after private planning and before
the carry goal. The prior wrapper serviced ROS callbacks on the same
thread as planning, making delayed callback servicing a plausible
cause. The old record lacks sample ages and CPU run-queue history, so
load cannot be ruled out. Static inspection shows `Preview` removes
`sorting_cylinder` from its private world, and the attachment helper
also removes that world object before attaching it. No live carry
preview was rerun after the escape.

Work on a dedicated feedback executor, stationary wait and mock tests
was started in `2026-12-01_batch13`, but the wrapper integration is not
finished or validated for motion. The settling-pose MoveIt sync and
20-trial runner remain unfinished. The current shared MoveIt cylinder
pose must not be assumed to match Gazebo. Request a new recovery plan
and approval before moving or resetting anything. Ask before pushing
these Batch 13 notes.

## Batch 17A diagnostic progress

Private C++ contact checker builds and reports contact pairs/depth for a synthetic invalid obstacle; saved-start control reported no collision. Recorded rejected states were reconstructed in captured scenes with and without bins; none changed boolean collision validity in this limited check. Historical scenes/ACM/trajectories were not retained; local URDF references missing meshes, so results are provisional. Full trajectory comparisons, successful controls and alternative IK/orientations remain outstanding. See Batch 17A REPORT.md and state_comparisons.jsonl. No motion or live scene modification was performed.

## Batch 17B — motion-free production planner work

Batch 17A is closed; its evidence and Batch 16 outcomes remain unchanged. `candidate_planner.py` adds a bounded, deduplicated and carry-aware alternative search to the existing pickup fast path. It retains the 41.96°/42° pickup caps, modeled limits, collision permissions and physical configuration. `SORTING_PICKUP_PLANNER=baseline` selects the old pickup strategy. Exact private collision scenes and bounded state traces are captured for new rejected checks. No robot motion or live scene modification was performed. The Batch 16 sustained-memory-growth stop remains recorded; sample 20 remains UNATTEMPTED in that evaluation.

In private planning, both modes found complete pickup-and-carry plans at 15/17 paired positions, including all five reconstructed earlier-rejected positions 12, 14, 17, 18 and 19. Sample 10 had no valid plan in the final seven-candidate search; sample 20 also had no valid improved plan, and baseline reached its deadline. Seven additional deterministic positions (21–27) passed both modes. The 1,500-second broader budget ended before 28–30 and original samples 1–7, 9, 11 and 15. Fast-path results do not establish an improvement over baseline. Two forced first-carry-rejection planning exercises reached the true fallback but did not find a subsequent valid candidate; a positive fallback was established only by mock tests. Do not infer motion readiness or mechanical unreachability. See `experiments/cylinder_sorting/2026-12-02_batch17b/REPORT.md`, `REGRESSION.md`, and the archived evidence for details, contacts, timings and memory.

## Batch 17B/17C — controlled fallback and stationary lifecycle

The approved 17B follow-up exercised three positions with test-only rejection of an actually validated first carry. Sample 21 then produced a complete collision-checked pickup and carry on a distinct candidate (maximum joint difference 0.073611 rad); samples 16 and 27 did not find a replacement. This is a positive controlled test, not evidence that natural planning success improved. Total sample 21 planning time was 121.60 s; phase-level breakdown was not instrumented. The improved mode remains the default and `SORTING_PICKUP_PLANNER=baseline` is the rollback. See the Batch 17B report and positive evidence archive. The selected sample 21 joint 2 was at the unchanged 41.96° pickup cap; mechanical margins remain unverified.

Batch 17C ran 30/30 stationary production `InstanceReset` lifecycle iterations, with no recorded service timeout, transport error or failed service reply. Direct independent scene-info readback succeeded in 191 instrumented calls; average 5.95 ms, maximum 228.15 ms. Two immediate readbacks needed a 0.5 s poll. This short low-load run does not prove the historical intermittent failures are fixed or establish their cause. No production scene-communication behavior was changed. Details, memory and a bounded recovery strategy are in `experiments/cylinder_sorting/2026-12-03_batch17c/REPORT.md`.

The original sample 20 cylinder was removed and restored as `sorting_cylinder_20261129_020_fdf1e61427624ae0a46aad3c625be3c3`, at the same seeded pose and green colour. The Batch 17C identity ledger is authoritative for this new instance; historical Batch 16 progress, trials and identity ledger were preserved byte-for-byte and still name the retired old instance. Batch 16 remains closed, its historical growth stop unchanged, and sample 20 remains UNATTEMPTED. Independent final status showed fixtures and cylinder consistent across scenes, active controllers, no attachment, an open gripper and 0.000343 rad saved-start error. No robot motion was commanded.

## Batch 17D — motion-free memory profile; pilot not started

Commit `8278daa` was pushed to `origin/main`. Batch 17B/17C remain closed with their documented limitations. Repeated full pickup-and-carry planning with a newly constructed private model grew post-cleanup RSS from 184.46 to 220.56 MiB over four passes; the existing sustained-growth detector fired. A fresh independently traced process reproduced a 14.74 MiB increase over two passes while traced live Python allocations fell slightly. Model construction alone remained near 166.4–166.5 MiB over four passes, and four planning passes reusing one model remained 183.68–183.72 MiB. This isolates a workload association, not a proven leak or native owner. No speculative production changes were made. Two fresh read-only reconnect checks passed and left no detected worker processes; one prior read-only reconnect experienced a Gazebo scene-info timeout, with subsequent bounded reads succeeding.

The explicitly stated condition that repeated abnormal growth in a fresh process prevents continuation was not satisfied. Batch 17E was not started, and no robot/gripper motion or scene mutation was commanded. Batch 16's historical stop remains unchanged. Details, raw phase timings, resource metrics and the new diagnostic stop are in `experiments/cylinder_sorting/2026-12-03_batch17d/REPORT.md` and `stop.json`. The user's separate post-pilot simulation-fidelity calibration proposal, including approximate measured base 80 g and link 1 30 g, is recorded in `FIDELITY_PLAN.md`; no dynamics calibration was started.

## Batch 17D/17E — model reuse and five-trial pilot

Commit `f6654ee` was pushed to `origin/main`. The user authorized a revised 512 MiB runner ceiling and a new pilot despite the preserved Batch 17D growth event. Production pickup previews now reuse an immutable collision model per runner, fingerprinting and rechecking the active descriptions each time while rebuilding kinematics and fresh scenes/state/objects/attachments/ACM. Three prior passing positions (8, 14, 16) passed the bounded reuse regression, with post-cleanup RSS 183.04–183.15 MiB. The finalized fingerprint implementation separately passed scene-refresh and full sample-8 planning tests. See the appended 17D report for limits of that comparison.

Batch 17E attempted its five specified positions. All five physically sorted into their matching bins. Trial 1 (sample 8) is ABORTED because the next Gazebo spawn returned unconfirmed after 5.003 s, despite subsequent presence and MoveIt readbacks. Trials 2–5 completed the full protocol. The five-consecutive-complete-success target was not met, and trial 1 was not repeated. Three scene-info timeouts occurred during trial-1 reset; a controlled simulator restart with verified old-service termination and a fresh sample-14 identity used one of two automatic recoveries. The first shutdown attempt reported a lingering MoveIt group; a second registered check verified it gone before restart. The restart used a collision-checked return. Later trial-4 preflight encountered one additional read-only scene-info timeout before the trial was marked in progress; the direct preflight read was corrected to use bounded independent retry and the same unattempted sample then ran. Across trial traces there were nine scene-info timeouts and two unconfirmed write replies (trial-1 spawn, trial-3 remove). The trial-3 old unique ID was independently absent and retired before proceeding.

Five fresh trial runners peaked at 225.16, 221.34, 224.10, 219.04 and 223.80 MiB; no 512 MiB or system-memory stop fired. Each exited without detected child processes. The final independent readback found all controllers active, no cylinder or attachment, an open gripper, synchronized fixtures and saved-start error 0.000272 rad. Batch 16's historical records and stop remain unchanged. See `experiments/cylinder_sorting/2026-12-03_batch17e/REPORT.md` and the evidence archive. The five-trial pilot is complete; simulation-fidelity calibration remains a separate future phase and was not started.


## Batch 18A — provisional mass model and qualifying cycle

Commit `780c1c6` was pushed after status and content verification. Batch 17E remains closed at 5/5 physical and 4/5 full protocol. A generated, selectable `--robot-model realistic` mass/inertia profile now preserves the original baseline as default. User-measured printed base and link 1 masses are approximately 80 g and 30 g; nominal servo masses and user-confirmed parent-link mounts are incorporated with explicitly documented provisional material, infill, hardware and placement assumptions. Total robot mass is 2.462870 kg baseline versus 0.433178 kg provisional; the latter is not a physical measurement. COMs and full inertia tensors are recalculated and checked. No joint limits, gains, geometry, physics or gripper configuration were altered.

Offline parsing, SDF conversion, geometry consistency, inertia admissibility and private-model planning for samples 8, 14 and 16 passed. After an authorized controlled restart, independent Gazebo and ROS runtime mass/inertia reads matched the realistic profile; stationary observation passed. One authorized sample-14 qualifying cycle completed physical sorting and the entire protocol. Relative to the baseline sample-14 trial, arm peak error was 0.012674 rad in both; realistic closure peak was 0.034109 rad, settled gap 19.8877 mm, release error 0.0229 mm and cycle time 350.24 s. Runner RSS peaked at 224.7 MiB, minimum sampled available memory exceeded 2486 MiB. Final independent readback found active controllers, no cylinder or attached object, open gripper, consistent fixtures and saved-start error 0.000361 rad. The running simulator used the realistic model; the startup default remains baseline.

Static gravity and full-link evidence, uncertainties, model comparison, source-backed actuator audit and qualification records are in `experiments/cylinder_sorting/2026-12-03_batch18a/REPORT.md`. The active position interface converts position error to velocity commands; effective downstream effort and velocity enforcement remain unverified and no effort limit was changed. Physical masses, servo characteristics, single-actuator gripper dynamics and mechanical limits remain unverified. Batch 16 records and historical stop remain unchanged.

## Batch 18B — isolated actuator tests; production qualification pending

Commit `894f078` was pushed and verified. The realistic simulator was stopped after a fresh state check for one-at-a-time isolated testing. A sandbox process-namespace mismatch initially caused the shutdown script to discard live host registry entries; the verified host process groups and start ticks were restored to the registry and the registered host shutdown completed. The test simulators also exited; final host check found no Gazebo or MoveIt process.

A one-joint DART/GazeboSimSystem position-controlled test with known 1 kg × 0.1 m gravity loading compared 0.1 and 2.0 N m limits. Starting from a hanging equilibrium, the 0.1 N m case reached −0.1226 rad against a −1 rad reference while its projected transmitted-wrench state was at −0.1 N m for roughly 5.36 s; it was still moving at the end of measurement. The 2 N m case reached −1 rad, with projected wrench −0.82464 N m consistent with the approximately 0.825 N m gravity estimate. A fast request yielded a 0.5000 rad/s measured peak and controller-manager limiter messages. These are evidence of effort- and velocity-limited behavior in this isolated configuration, not a direct measurement of motor command or proof of the enforcing layer. The first horizontal low-limit case hit a joint stop before activation and is not a clean saturation result.

A generated provisional profile changes only the five arm effort tags (10/10/1/1/1 to 1/1/1/0.17/0.17 N m), layered on the realistic mass profile. Offline URDF, SDF and invariant checks passed. Actual provisional startup is gated: production effort feedback and saturation/loss-of-control monitoring are not yet implemented or validated. Therefore no staged arm motions, actual production torque measurements or qualification occurred. The existing baseline and qualified mass-only modes are unchanged. Complete evidence and next steps are in `experiments/cylinder_sorting/2026-12-03_batch18b/REPORT.md`. Batch 16 historical records and unrelated `boundary_checks.jsonl` were not changed by this work.

## Batch 18B continuation — feedback work and unresolved cancellation safety

Commit `08e0a01` was pushed and verified. The provisional model adds five arm effort-state interfaces without changing the position-command interface; offline model/cache checks pass. The feedback executor retains finite projected joint-wrench values and joint/controller timestamps. The projected wrench is not a directly measured actuator torque. An isolated repeat recorded synchronized controller feedback: at the 2 N m limit, the loaded joint reached its goal and final wrench −0.82464 N m matched the approximately 0.825 N m gravity calculation, but synchronized controller tracking error briefly reached 0.02293 rad, above the mandatory 0.02 rad guard. The 0.1 N m case failed to reach the goal and recorded 0.9274 rad peak error. Original case data lacked synchronized controller timestamps; their replay is approximate. See Batch 18B report and `case_synced_*.json`.

A tested pure monitoring-policy prototype is present but is not integrated with production cancellation. The production wrapper cannot yet guarantee a safe pause/shutdown when a torque-limited arm continues to move after cancellation, and the feedback/watchdog/cancellation integration has not been validated during blocking planning or overload. The actuator startup gate therefore remains closed; no production arm motion or qualifying sort occurred. The simulator is stopped. Do not assume the prototype is production-ready or clear the gate. Complete and validate checked cancellation, post-cancel stationary verification and simulator pause/shutdown before startup. Baseline and realistic mass-only configurations remain available.

## Batch 18B continuation — isolated emergency-stop checks

Commit `1b48cf2` was pushed and verified. The installed `/world/empty/control` pause service was tested with a headless isolated simulator; fresh world statistics confirmed paused state and unchanged simulation time and iterations across 0.203 s. Mock tests exercised latching, cancellation/pause concurrency, stale and tracking fault routing, and shutdown selection. The first real injected-unconfirmed-pause shutdown failed: SIGINT left the isolated server and children alive, which were then explicitly stopped after verified process inspection. The isolated launcher was made headless and a bounded INT/TERM/KILL implementation using verified process identities then terminated the single isolated group; the later extra unknown-survivor check remains untested live. The isolated test shells did not run the independent memory watchdog. Final host process check showed no Gazebo or MoveIt, with approximately 3111 MiB available.

These helpers are not integrated into production execution or its separately managed simulator, robot and MoveIt process groups. Actual action cancellation, persistent movement after cancellation, live feedback-loss handling and behavior during blocking planning remain unverified. Therefore the provisional actuator startup gate remains closed, no production motion or qualifying cycle occurred, and Batch 18B is incomplete. Details, failed and successful test evidence, and next steps are in the Batch 18B report. The baseline and mass-only rollback modes remain unchanged.

## Batch 18B continuation — production guard and managed shutdown tests

Commit `b0193b8` was pushed and verified. A separate guard-process prototype, persistent fault latch, feedback and memory monitoring, runner heartbeat checks, and verified multi-group shutdown adapter were implemented. On the real managed mass-only stack without motion, absent arm-effort feedback triggered a latched fault, both controller cancel services returned code 0, and fresh Gazebo statistics independently confirmed pause at sim time 40.523 s. Since no goal was active, this is not an active-goal cancellation test. A separate injected unconfirmed-pause test stopped the real Gazebo, robot-stack and MoveIt registered groups with no surviving members. One intermediate startup reported a controller-service timeout and was safely stopped before a successful retry; its logs contain an unexplained approximately 1 h 39 min timestamp discontinuity.

The guard launcher is not yet connected to startup or qualification, active-profile detection is environment-dependent, and a fault can latch between a heartbeat check and goal submission. Active-goal cancellation, continued motion after cancellation, stale feedback during blocked planning and the current combined memory/watchdog configuration are unverified. A shutdown-adapter hardening change after the live test has mock but not live coverage. The calibrated startup gate remains closed; no calibrated arm motion or qualification occurred. Full evidence is in the Batch 18B report. Final process check found no Gazebo/MoveIt and 3166 MiB available. The unrelated boundary file and all historical records remain untouched.

## Batch 18B continuation — calibrated qualification stopped during grasp stabilization

Commit `a3d8495` was pushed and verified. A runtime-bound, startup-managed independent guard and watchdog, cross-process goal-admission/latch interlock, verified Gazebo/MoveIt joint-limit classification and fail-closed guard-loss handling were implemented. Mass-only tests passed normal guarded 0.005 rad motion/return, active-goal cancellation, fault during admission, actual stale feedback during motion, pause ahead of deliberately delayed cancellation, guard-process loss, and fault overlapping a real plan-only MoveIt call. The planner wait was subsequently changed to check the guard; that latest change was not separately retested in the same live overlap scenario.

The provisional actuator model started with all five actual Gazebo axis limits and MoveIt descriptions consistent at 1/1/1/0.17/0.17 N m and 0.5 rad/s. Initial and saved-start holds, small joint 1/2/4 movements, guarded saved-start return, and a collision-checked free-space approach/return all passed. Sample 14 was restored with fresh identity `sorting_cylinder_20261129_014_a356a24bb1f74a6a84e95df8455b9df8`.

The single calibrated qualification was ABORTED during grasp stabilization when the guard latched sustained near-limit projected wrench. Physics pause was independently confirmed; no lift or release occurred and physical sorting is UNKNOWN. The last 5 Hz near-limit sample was joint 5 at −0.168210 N m against 0.17 N m, 0.226 s before latch; the exact trigger sample was not logged, and projected wrench is not direct motor torque. Closure controller succeeded, last modeled gap was 19.8917 mm, but stabilization was not verified. Peak arm action tracking error was 0.012418 rad. Final readback: paused, gripper closed near the seated cylinder, no MoveIt attachment, fixtures consistent, cylinder Gazebo/MoveIt discrepancy 0.087 mm. Fault remains latched. No automatic recovery, unpause, retry or further motion is authorized from this event. See the Batch 18B report and evidence archive.

## Batch 18B — reaction-wrench review and successful fresh retry

Commit `9e5cf71` was pushed and verified. The previous paused session was never unpaused; it was shut down and its historical fault preserved. Its available last near-limit joint-5 sample showed controller tracking error −0.00001435 rad and measured velocity 0.0005472 rad/s. The exact trigger sample and duration were not recorded; the evidence shows an ambiguous reaction-wrench threshold stop, not confirmed motor saturation or documented loss of control. The six independently commanded simulated gripper joints are downstream of joint 5 and could transmit closure/contact reactions; causal attribution is unproven. A new policy records sustained near-limit reactions and faults if accompanied by elevated tracking error, commanded-motion stall or unexpected drift, while retaining the mandatory 0.02 rad tracking and freshness/collision/emergency stops. Focused tests passed. The planning-wait fault retest independently confirmed paused physics but its planning cancellation acknowledgement was unconfirmed; the old test processes were terminated before proceeding.

One explicitly authorized fresh-identity sample-14 retry completed successfully: jaw gap 19.88796 mm; stabilization 0.916 s; first/total lift 4.9956/24.9801 mm; contained in the green bin; release error 0.01882 mm; final saved-start error 0.0003315 rad; full reset complete. Peak arm tracking was 0.012702 rad, hold 102.09 s and wall cycle 361.55 s. A joint-5 near-limit reaction was logged with low tracking error, without a new fault; sampled projected wrench is not direct motor torque. RSS peaked 224.71 MiB, available memory remained above 2494.95 MiB. Final status: calibrated simulator running, guard active, controllers active, gripper open, no cylinder or attachment, fixtures synchronized. Original fault and earlier controlled-shutdown latch remain unchanged. See Batch 18B report and `retry_evidence.tar.gz` for full evidence. No physical hardware operation occurred.

## Batch 18C — offline one-input gripper analysis; Gazebo coupling blocked

Commit `249c053` was pushed and verified. Batch 18B is provisionally qualified with both its original ABORTED attempt and successful fresh retry preserved; projected reaction wrench is not direct motor torque, one planning-cancellation acknowledgement remained unconfirmed despite verified physics pause, and physical actuators are unvalidated.

Batch 18C inspected the active six-command gripper and existing four-bar solver. A new offline one-coordinate virtual-work/limited-servo model, geometry sweep and illustrative compliant contact calculation passed five focused tests. At modeled 20 mm aperture the gap derivative was −58.22 mm/rad and a nominal 0.17 N m produced a purely ideal 2.92 N per-finger force estimate, not a measured contact force. Real servo attachment, friction, material stiffness, efficiency and mechanical limits remain unverified.

The qualified simulator was stopped and a single headless isolated DART mimic probe was run with memory protection. The driver moved 1.479 rad while the follower stayed at zero, and Gazebo explicitly reported the installed engine does not support the tested mimic constraint. The matching gz_ros2_control source shows mimic following via follower velocity commands, which does not establish a passive shared-torque transmission. No new gripper Gazebo profile or sorting qualification was completed. A tested power-conserving coupling/custom system or equivalent physically validated reduced model is still required. The isolated server exited; the simulator is stopped and prior profiles and historical records are preserved. See `experiments/cylinder_sorting/2026-12-04_batch18c/REPORT.md`.

## Batch 18C continuation — single-actuator Gazebo benches; deferred

Commit `bc31a14` was pushed and verified. Two force-only single-actuator prototypes ran serially on the installed DART engine under the existing memory watchdog. On parallel rails, one command clipped at 0.17 N·m and backdrove under 4 N per jaw. The centered cylinder reached a 20.000 mm gap with roughly 2.15 N measured normal per pad and resisted a 4.25 N upward input. The reduction omits 16.7–19.2 mm of transverse finger travel and cannot replace the original collision sweep or six-joint feedback. Timestep refinement reduced the measured work-balance residual. Exact passivity was not established.

The original-geometry fixed-wrist bench used one powered rotary coordinate and bounded nonlinear compliant followers. With the final bench gains, closure tracking peaked at 0.03769 rad and a qualifying isolated gap/position/displacement window began at 2.427 s. Despite the stable 19.916 mm gap, the cylinder rose 3.119 mm under a 0.220 N upward pull. The measured seated pad normals at 3 s were only 0.01385 and 0.00478 N. The fixed wrist cannot establish actual joint-5 reaction during a carry. There was no production gripper profile, arm motion or sorting trial.

Batch 18C is deferred. The simulator is stopped, Batch 18B is the qualified rollback and historical records and guard latches were preserved. The Batch 18C report documents the test commands, raw traces, measurements needed from the physical linkage and the remaining production-validation requirements. No hardware was commanded.

## Batch 18E — guarded Gazebo sorting performance qualified

The 1.0 rad/s unloaded probe tripped the independent 0.02 rad joint-1 tracking guard at 0.020078 rad. Gazebo pause was independently verified, the session was stopped, and the latch was preserved. The user authorized a fresh 0.5 rad/s reference session. The 1.5 and 2.0 rad/s profiles remain experimental and did not move in Gazebo.

The reference-velocity model completed two uninterrupted green sample-14 cycles with a 13.5 s descent, 2.0 s first lift, and a 6.706 s additional lift set by the 0.07 rad/s contact-phase limit. The 4/9 s lift trial also sorted and reset after a software interruption and verified held-state recovery. Prepared carry revalidation passed. Archived paired collision replay matched all 3,602 decisions with and without the optional distance result. Skipping the unused distance result during execution validation reduced validation wall time from 66.49 to 22.86 s while preserving collision checks and on-failure contact diagnostics.

Fastest qualified run was 218.88 s through reset and 221.90 s including preflight, compared with 361.53 s in Batch 18B. Grasp hold fell from 102.09 to 55.17 s. The cylinder settled in the green bin, with 0.01266 rad peak arm tracking error, 0.089 mm pre-release error and 0.000284 rad saved-start error. The 180 s objective remains open. Batch 18C stays deferred and the original startup and trajectory settings remain the default. See the Batch 18E report and evidence.

## Batch 18E continuation — three-colour qualification and Batch 19 freeze

The historical fdf481a file list was verified and the commit pushed to
origin/main. Host readback found the previous reference Gazebo session
running at saved start. It was stopped before the new guarded experiments.
The archived 1.0 rad/s failure was joint-1 position-loop lag at gain 0.1
and 100 Hz, with 0.020078 rad error, a 0.252 rad/s reference, a 0.223 rad/s
measured speed, matching feedback timestamps and low joint-1 reaction
wrench. Gain 0.2 passed that same unloaded trajectory at 0.012104 rad
maximum error over outbound and return. Physics stayed at 1 ms per step.

The 0.75 rad/s unloaded test passed. One green sort aborted during the
agent-server interruption at closure. The fresh 0.75 retry physically
sorted and returned but aborted at Gazebo reset readback. Fresh-process
scene probes subsequently verified all three 1.0 rad/s resets. Green,
red and blue cycles at gain 0.2 took 149.97, 146.03 and 163.62 s. The
selected profile measured 0.308 rad/s peak arm speed and 0.012364 rad
peak arm tracking. Maximum sampled J1–J5 projected reaction magnitudes
were 0.0407/0.2210/0.1112/0.0311/0.1688 N·m, with no suspected saturation
or safety trip in those cycles.

The 1.5 rad/s model passed the unloaded probe and green and red cycles
in 173.83 and 178.82 s. Actual arm speed reached 0.468 rad/s and peak
tracking reached 0.018732 rad. Blue preparation timed out after spawn,
before MoveIt sync and before motion. The 2.0 and higher model settings
were withheld because the measured lag predicts errors over the fixed
tracking budget at their free-space targets. No effort or acceleration
limit was raised.

Batch 19 is frozen at the three-colour 1.0 rad/s configuration, gain 0.2,
100 Hz, 0.30 rad/s free-space command cap and 0.60 rad/s² acceleration.
The 218.88 s reference remains available. Batch 19 seed 20261208 and its
20 coordinates and criteria are published in the continuation folder.
Zero evaluation trials ran. The final simulator was stopped. The
continuation report, results and evidence preserve all attempts, guard
outcomes and outstanding scene-transport findings. Vision, single-servo
gripper dynamics and physical calibration remain deferred.

## Batch 19 — partial randomized evaluation and presentation evidence

Batch 18E speed optimization is closed and successfully qualified.
Commit 230a1bd is on origin/main. Batch 19 used the frozen 1.0 rad/s profile,
gain 0.2, 100 Hz controller, 1 ms physics, existing collision and command
guards, and the exact 20-row seed-20261208 manifest. The 218.88 s configuration
and the earlier profiles remain available.

Nine trials were attempted in order. Five completed the full protocol,
seven verified settled bin containment, four were aborted, and two
physical outcomes are unknown. Trial 1 sorted physically but its next
spawn reply was unconfirmed. The stopped-host recovery prepared a fresh
identity for trial 2, and subsequent reset mutations used fresh transport
processes with the same acknowledgement and readback requirements. Trials
6 and 7 exhausted their bounded collision-checked planning searches and
used validated automatic recoveries. Trial 9 sorted physically and the
return planner rejected its trajectory before issuing motion. Recovery 4
rejected the same return validation, exhausting the budget. Trials 10–20
remain unattempted, with all original coordinates and colours preserved.

Complete and uninterrupted protocol success were 5/9 each (95% Wilson
26.7–81.1%). Verified physical sorting was 7/9 across attempts (45.3–93.7%)
and 7/7 among determinate outcomes (64.6–100%). Complete cycle wall time
averaged 170.28 s across five successes, with a median of 177.99 s.
Peak arm action tracking was 0.01247 rad and peak measured arm speed
was 0.312 rad/s. The [Batch 19 report](experiments/cylinder_sorting/2026-12-04_batch19/REPORT.md)
contains the full denominators, timings and separate outcome labels.

The separate plan-only grid passed 10 of 12 frozen-model positions. The
workspace map identifies all source configurations across 49 positions,
including the 11 untested manifest entries. The presentation directory
contains reproducible evidence, tables, charts and demo instructions. The
managed Gazebo session was stopped after final independent scene readback.
Vision, physical calibration, single-servo gripper redesign and further
speed optimization remain deferred.

## Batch 19 — completed randomized campaign after reviewed restart

The approved commit ffdd5e5 was verified and pushed to origin/main.
The diagnostic isolated Trial 9's stop to pre-execution velocity or
acceleration replay. Its original rejected return trajectory and
private return scene were unavailable. A labelled private reconstruction
reproduced acceleration excursions around 1.77 rad/s² in four of eight
returns and found four routes that passed frozen collision and execution
checks. No return motion was sent in the diagnostic.

The operator authorized one fresh simulation startup before sample 10,
and amended the recovery cap from four to six cumulatively. The
continuation retained the exact manifest and frozen motion settings,
including the 1.0 rad/s ceiling, gain 0.2 and 0.02 rad tracking limit.
There was no return-timing recurrence. Samples 11 and 18 exhausted
bounded planning and used the two remaining recoveries. Sample 20
completed with verified reset and the managed simulator was stopped.

All 20 samples were attempted once. Verified physical sorting was 16/20
(95% Wilson 58.4–91.9%), or 16/16 among determinate outcomes
(80.6–100%). Complete and uninterrupted protocol success were 14/20
each (48.1–85.5%). Six attempts aborted and four physical outcomes were
unknown. Complete-cycle wall time averaged 150.09 s across 14 cycles.
The original five complete cycles averaged 170.28 s and the continuation's
nine averaged 138.87 s. Peak measured tracking error was 0.01247 rad.

The [campaign report](experiments/cylinder_sorting/2026-12-05_batch19_continuation/REPORT.md)
and [presentation index](experiments/cylinder_sorting/2026-12-05_batch19_continuation/README.md)
contain per-segment and combined results, Trial 9 evidence, audited
recovery timing, charts and the existing 49-coordinate feasibility map.
The review ZIP includes the updated handoff, demonstration instructions
and individual trial records. The historical report and guard records
remain preserved.

The presentation configuration is frozen at the Batch 18E settings.
The original preflight recorded checkout 230a1bd and the continuation
recorded ffdd5e5. Fresh reset transport was in use from Trial 2 through
Trial 20. The operator restart changed campaign administration and the
recovery allowance. The motion planner, controller, validation and
robot settings were retained. The approved continuation commit 3919112
is on origin/main. The review ZIP is at the workspace root.
Demonstration visuals still need to be captured.

## Persistent three-cylinder presentation demonstration

A separate marked pickup platform adds a 10 mm visual grid to the
existing 60.32 × 197.81 × 40.00 mm collision box. The base, pickup
surface height and bin poses are unchanged. All three original
candidates fit with 31.18 mm minimum centre spacing. The private
planning sequence verified pickup and carry with all three cylinder
identities and the projected prior drops represented as obstacles.

The initial subscription stopped before the first pickup because the
cache could contain an active pose before passive monitoring armed.
The separate runner now waits for the complete set of fresh poses.
The unchanged scene, saved start and same guard passed re-admission.
Green 14, red 16 and blue 13 then completed automatically in
496.38 s with verified containment and return for each cylinder,
without scene reset or intervention during sorting. Peak recorded
arm tracking error was 0.01232 rad. The independent closeout verified
matching Gazebo and MoveIt poses for all three settled identities.

A five-cylinder pickup layout passed geometric spacing using two
additional positions from archived single-object successes. The
current 10 mm bin-centred release envelope cannot establish positive
separation for two 20 mm cylinders in one bin. The five-object run
was not admitted. Batch 19 and the qualified single-object motion
and rollback settings remain available. See the [separate demo report](experiments/cylinder_sorting/2026-12-06_presentation_multi_object/REPORT.md)
for metrics, archive and reproduction instructions.

## Integrated workstation build and protected qualification stop

The separate workstation configuration uses a 430 × 400 × 8 mm
baseboard, 128 mm square arm mount and a 200 × 90 mm pickup platform
at Z 40 mm. Three 5 mm walled colour trays have proposed slot centres
38 mm apart. Colour, coordinate grid, slot markings and four camera
reference patterns are visual only. The previous one- and three-object
demonstrations and Batch 19 evidence remain available. The qualified
three-object rollback is bdcb02b on origin/main.

The initial red tray failed the saved-start clearance requirement before
staging. The revised outward-facing tray and enlarged baseboard passed
both live and saved-start collision checks and synchronized the three
pickup identities. All three private pickup, carry, opening, retreat
and timed return plans passed. The five-position visual preview used an
isolated static Gazebo world with no controllers or physics.

The first live run stopped on a ROS-context failure before pickup.
The same intact scene and guard were verified and re-admitted. The
robot completed closure and the commanded first 5 mm arm lift. The
immediate cylinder readback showed 0.00 mm cylinder rise below the
mandatory 4 mm threshold. The runner stopped after 156.33 s without
a carry, release or return. Later independent readback showed the
green cylinder approximately 5.00 mm higher in Gazebo than its last
synchronized MoveIt pickup pose. The subsequent observation cannot
validate the original lift boundary or authorize continuing from it.

No live placement completed and the five-cylinder motion was never
admitted. The managed simulator was stopped after readback and
screenshots. The [workstation record](experiments/cylinder_sorting/2026-12-06_workstation/REPORT.md)
contains the exact dimensions, outcomes, timings, reproduction, stills
and evidence. New motion requires approval and review of the
post-lift pose timing and synchronization.

## Integrated workstation lift timing diagnosis

The operator-approved 992006f baseline was pushed with the workstation
marked as unqualified. The geometry remained fixed. The rollback
comparison found a constant published cylinder pose throughout the
original closure and lift despite advancing pose-message timestamps.
The historic one-shot and continuous read used the same published
pose data. The old record cannot distinguish delayed physical motion
from stale pose data.

The fresh guarded Gazebo session 20261206T070702Z-7555 reconciled the
same staged identities after readback timeouts, synchronized MoveIt,
checked stationary ROS/Gazebo clock agreement and passed three private
plans. An isolated state reader recorded green cylinder Z at 50.0030,
51.2059 and 55.0038 mm before, during and after the first lift. The
matching dynamic samples corroborated the measured rise. The successful
arm result preceded a snapshot dispatched after endpoint checks. That
snapshot was 124 ms ahead of the last action feedback, outside the
100 ms gate. The runner stopped without a carry or placement. No
five-object planning or motion was admitted.

The follow-up dispatches the independent snapshot on action-result
observation and preserves endpoint validation and all motion gates.
A read-only test and four regression tests passed. The managed session
was stopped with the protected evidence archived. Review the
[lift diagnostic](experiments/cylinder_sorting/2026-12-06_workstation/LIFT_DIAGNOSTIC.md).
A fresh motion qualification requires authorization.

## Corrected lift timing passed and carry attachment gate stopped the run

The approved 2853e1a commit was pushed. The fresh Gazebo session
20261206T072252Z-9959 passed synchronized scene and stationary timing
checks and all three private plans. Green 17B-14 passed the corrected
first-lift snapshot check. The request was dispatched 0.345 ms after
the observed action result. The state was 66 ms ahead of the last
action feedback, below the 100 ms limit. The verified rises were
4.996 mm initially and 24.983 mm in total.

Carry was cancelled, acknowledged and stationary after the existing
4 mm attachment guard reported 4.110104 mm. Peak arm tracking was
0.010831 rad overall and 0.004516 rad on the cancelled carry. Carry
pose timestamps lagged action feedback by 826–1767 ms. At the last
emitted overlap, comparing by receipt order gave 3.603 mm offline
deviation. Comparing at the pose's simulation time gave 0.0066 mm.
Five supported timestamp-aligned comparisons and independent stopped
pose readback support timing skew as the cause of the carry stop.
The delay source was not isolated.

The episode ended after 140.51 s, with zero placements and no
five-object planning or execution. Gazebo was shut down after
readback and the stopped-scene photos. The [qualification record](experiments/cylinder_sorting/2026-12-06_workstation/CARRY_STOP.md)
links both live views and the raw timestamped evidence.

## Isolated, timestamp-aligned carry feedback and protected live stop

The approved a846108 evidence commit was pushed. Earlier asynchronous
carry poses had advanced 2.131 s in 1.374 wall s while action stamps
advanced 1.191 s, consistent with delayed delivery catching up. The
integrated full publication measured 505 poses and 30.4 kB, versus
19 poses and 1.5 kB for the dynamic topic. Both ran near 58 Hz at rest.
A bounded local interpreter stall reproduced old deliveries even
on the smaller in-process topic.

The workstation-specific monitor uses a separate dynamic pose reader,
bounded controller-state history, a latest ROS sim clock, and joint
interpolation between close samples. It rejects missing, stale,
out-of-sequence, and unbracketed observations. Existing grasp, lift,
attachment, controller, actuator and memory protections remain active.
Eight regression checks and 580 stationary comparisons passed.

One authorized live run in 20261206T101231Z-14035 passed three private
plans and both green-cylinder lift gates. The aligned carry monitor
recorded 147 matched comparisons with peak error 0.04362 mm. Legacy
pose stamps still lagged the independent clock by 352–1817 ms. The
isolated monitor then rejected an unpaired observation older than
100 ms and acknowledged cancellation. The exact expiry component was
not captured. No placement or five-object plan was admitted. The
managed session was stopped after independent scene readback and
screenshots. See the [full qualification and diagnosis](experiments/cylinder_sorting/2026-12-06_workstation/CARRY_ALIGNMENT.md).

## Native and physics-observer monitoring benches

The approved 3856fee revision was verified and pushed to origin/main.
Two managed Gazebo benches staged the integrated three-object scene and
passed private planning. No arm goal was sent. The native subscriber
reproduced a 116.13 ms dynamic-pose callback gap and burst while arm
and clock feedback advanced. The gap preceded the Python receiver.

An opt-in read-only physics post-update observer paired 1,140
consecutive poses at 100 Hz simulation time. Its p99 producer-to-check
latency was 20.99 ms and its maximum was 25.70 ms. The last comparison
expired at 103.88 ms when the next pose could no longer get an arm
bracket and all three inputs fell quiet for 88–94 ms. No evidence of
attachment movement appeared in the matched comparisons. The source
of the joint stall remains unresolved. Seventeen offline tests passed.
Neither sustained simulator benchmark completed, so the simulator fault
injections and both sorting trials were not admitted.

Gazebo was stopped and both shutdown latches were retained. Further
work is paused pending operator approval. The qualified narrow-platform
demonstration remains the presentation fallback. See the
[feedback record and raw evidence](experiments/cylinder_sorting/2026-12-06_workstation/FEEDBACK_PIPELINE.md).

## Same-iteration workstation observer and source attribution

The approved 7c4bc4e revision was verified and pushed. A distinct
set of reviewed stationary diagnostics compared the qualified narrow
scene, the integrated workstation and the robot alone. The historical
repeat-bench rejection remains in force for that procedure. There were
no robot goals. All four narrow/integrated private planning sequences
passed and all managed sessions were stopped.

The new selectable physics-state observer reads all five arm and six
gripper actual joint positions and the monitored model poses in one
Gazebo physics iteration. It retains independent ROS controller and
clock liveness, action tracking, actuator, memory and safety guards.
All 26 offline checks passed, including displacement, stale, missing
and reordered observations. An actual Gazebo pause produced a stale
physics rejection in replay and latched the independent actuator guard.

The robot-only trace reproduced a 112.28 ms physics gap. Integrated
parallel and serial post-update captures reached 136.45 and 141.56 ms.
Native DDS diagnostics separated a 172.74 ms source-to-receive delay
from Python callback scheduling. UDPv4 reduced the measured DDS
maximum to 7.09 ms, but physics and arm gaps still reached 110.22
and 111.49 ms. Replay accepted 3,018 synchronized UDP observations
before an independent arm freshness stop. Linux recorded server futex
waits but the lock owner remains unidentified. The environment's
performance-event permissions prevent unprivileged scheduler tracing.

No full three-object or five-object sorting run was admitted.
The accepted geometry, qualified narrow and single-object demos,
Batch 19 and boundary_checks.jsonl were preserved.
[Source attribution, measurements and reproduction](experiments/cylinder_sorting/2026-12-06_workstation/SYNCHRONIZED_STATE.md)

## Simulator progression and Gazebo wait attribution

The approved 2d7afbe revision was verified and pushed. Full-phase
Gazebo timing, native DDS timestamps, Linux process and thread
metrics and a guest heartbeat were captured during stationary
120-second windows. The controlled five configurations were the
robot alone, preserved narrow scene, integrated scene, integrated
with UDPv4 and integrated with the same-iteration observer. All scene
cases passed private planning. Guarded sorting admission remained
closed under the unchanged 100 ms threshold.

The robot-only trace recorded a 681.78 ms step and a simultaneous
620 ms independent scheduler-sample gap. In a separate integrated
pattern, the guest heartbeat kept advancing while Gazebo stalled.
Two scoped caller traces identified the PostUpdate completion barrier
in SimulationRunner. The late worker and host contribution remain
unresolved. This matched DDS comparison did not reproduce the prior
large UDPv4 latency improvement. The same-iteration observer's p99
collection took 0.147 ms, with a 111.44 ms source gap.

All 35 offline tests passed. All diagnostic sessions were stopped,
with previous and new latches preserved. No live sorting
qualification or five-object planning began. The native
Ubuntu and UTM comparison procedure is ready for review.
See [progression measurements and the clock audit](experiments/cylinder_sorting/2026-12-06_workstation/PROGRESSION.md).

## 5 GB Ubuntu VM comparison and PostUpdate worker attribution

The guest reported four CPUs, 4,485,800 KiB of usable RAM and 4 GiB of
swap after the operator reduced its UTM allocation from 6 GB to 5 GB.
The three matched 120-second stationary windows used the robot and
diagnostics from `579b8eb`. Both integrated workloads passed three
private plans. The robot-only maximum step gap fell from 681.78 ms
to 6.61 ms and its arm gap from 738.40 ms to 17.95 ms. The initial
robot-only DDS delivery burst reached 330.56 ms. Its maximum after
the first second was 3.88 ms.

The integrated default-DDS and observer runs each exceeded the 100 ms
step threshold six times. Their longest steps were 102.63 ms and
109.56 ms. The observer source gap reached 123.12 ms. The independent
heartbeats stayed below 10 ms. The lowest guest available memory was
1,503.9 MiB, above the mandatory 1 GiB floor. The observer crossed the
1.5 GiB warning threshold, and integrated default DDS recorded 20,399
pages swapped out compared with zero in the corresponding 6 GB window.
The operator is monitoring macOS separately.

A separately instrumented 120-second window identified
`SceneBroadcaster::PostUpdate` on TID 8807 as the last callback in
five 99.92–106.50 ms completion-barrier waits. It used at most 0.118 ms
of thread CPU in those calls. The internal wait owner is unresolved.
The extra trace also registered a 139.91 ms guest heartbeat gap and
246.40 ms simulation step during a broader interruption.

All 35 existing offline tests passed. Gazebo was stopped after all
four diagnostic windows. The 100 ms admission requirement kept
three-object execution and five-object planning and execution held.
All historical results, guard records, rollback configurations and
`boundary_checks.jsonl` were preserved.
[Matched measurements, methodology and raw evidence](experiments/cylinder_sorting/2026-12-06_workstation_memory_5gb/README.md)

## 2026-12-06 — SceneBroadcaster offline investigation and reboot hold

Verified the seven paths and whitespace in approved study commit `532a62c`.
Pushing that exact commit to `origin/main` returned “Everything up-to-date.”
The 5 GB tests did not resolve integrated freshness failures and increased
guest paging. The operator intends to restore the original VM allocation
to 6 GB with four CPUs. Gazebo and MoveIt processes and active manifests
were absent at the offline check. The 36 historical guard directories were
preserved.

The operator supplied ten approximately one-second macOS `vm_stat`
intervals. Excluding the initial cumulative row, they showed zero new
swap-outs, approximately 32 MiB of swap-ins, and approximately 1,218 MiB
compressed and 1,842 MiB decompressed in uncompressed page equivalents.
These observations were not aligned to individual Gazebo stalls and do
not attribute them to host memory management.

The ROS vendor release recipes and installed binaries identify Sim
10.5.0 and Transport 15.1.0. Transport's ZeroMQ service reply, request and
discovery paths can sleep for 100 ms when connecting a new endpoint while
holding the shared recursive mutex also taken by SceneBroadcaster's
publisher connection checks. Source and installed ARM64 disassembly
confirm the path. The worker archive did not capture the internal
operation or lock owner. Four coarse archived scheduler brackets for
the SceneBroadcaster worker show 26.71–68.87 ms of accumulated Linux
runnable delay around the affected waits. Guest scheduling and host
vCPU interruptions still require separate evidence.

Built an isolated, version- and hash-checked SceneBroadcaster plugin
with bounded spans for mutex acquisition, connection checks, publication,
ECM state construction and service handling. The plugin registered all
four expected interfaces, and an offline socket smoke test passed. Added
build-ID-gated Transport probes for mutex identity and owner TID and a
stationary query workload to compare fresh versus persistent clients.
Tracefs access was denied, so the kernel probes and live overhead remain
unverified. No installed library or production configuration changed.

Live Gazebo, stationary validation, sorting qualification and native
migration remain held. Next action is the approved 6 GB stationary
comparison with the existing 100 ms, 4 mm and 0.02 rad limits and all
guard, feedback, clock, emergency pause, interlock and memory checks.
Batch 19, qualified demos, rollback profiles, guard history and the
pre-existing local state of `boundary_checks.jsonl` remain intact.
[Source, diagnostic build and controlled comparisons](experiments/cylinder_sorting/2026-12-06_scene_broadcaster/README.md)

## 2026-12-06 — 6 GB SceneBroadcaster and Transport comparisons

Verified and pushed the approved reboot and offline diagnostic commits
`6c79d94` and `1a3b52a`. The restored VM reported 5,515,948 KiB usable
RAM, four online CPUs and 4 GiB swap. The stock 120-second stationary
window had zero lost iterations and a maximum 6.19 ms physics step.
The first instrumented world and default server config inadvertently
loaded two broadcasters. That attempt was stopped and preserved, and
the valid rerun used a private matching server config and verified
exactly one instrumented broadcaster with all expected endpoints.

The user-space diagnostic saw the publisher's dynamic-pose connection
check block for 100.062 ms on the same `NodeShared::mutex` while Transport
service receive TID 9542 slept in the new-reply-endpoint branch. The
waiting worker was TID 9682, and the overlap was 99.856 ms. The
worker used 0.0478 ms CPU. The 6 GB independent workloads produced
0, 2, 14, 1, 5 and 3 matched waits for monitoring, private planning,
planning with optional status, persistent queries, fresh-endpoint
queries and overlapping queries, respectively. The persistent client's
single wait occurred on its first request. Instrumentation added
approximately 4.83 µs to median sampled SceneBroadcaster callback
duration in the paired monitoring windows. No system libraries changed
and no kernel tracing restriction was bypassed.

The selectable independent persistent reader issues a new bounded
scene request for each verification. It serializes requests and fails
closed on missing, malformed or timed-out replies. All nine private
plans passed over 360 seconds of monitored workloads, with zero
Transport reply sleeps or same-mutex waits after warmup. Warm service
readbacks took 30.41–72.32 ms. Maximum physics step, observer source
gap and guest heartbeat gap were 45.86, 87.31 and 32.06 ms.
Native arm startup gaps still reached 339.95 ms, with a 335.07 ms
native clock startup gap. After the initial three seconds the arm
maximum was 89.30 ms. These are separate DDS receiver startup
observations, and the full-window 100 ms admission gate remains closed.
The 4 mm attachment and 0.02 rad tracking thresholds and all guard,
feedback, clock, interlock, pause and memory checks remain in force.

All managed sessions stopped. No robot motion goal, workstation
qualification or five-object plan was admitted. All 39 pending guards,
Batch 19, qualified demos, rollback profiles and the pre-existing local
state of `boundary_checks.jsonl` were preserved. Next, isolate DDS
startup with a continuous receiver in a reviewed stationary session and
complete the existing admission procedure before qualifying. New work
was kept local for push approval.
[Measurements, reproduction and raw records](experiments/cylinder_sorting/2026-12-06_scene_broadcaster_6gb/README.md)

## 2026-12-06 — Continuous DDS subscriber lifecycle

Verified the 31 committed paths in `3f4a8ba` and pushed that exact
commit to `origin/main`. Rechecked the 39 previously pending durable
guard records before starting the authorized stationary capture. Both
native and production-class DDS receivers remained connected through
startup, staging and a complete persistent three-object private
planning set. A late pair was added in the guarded stationary session
after the first complete corrected set.

The early native and Python arm callbacks both had an approximately
333 ms advancing gap during staging, despite 34 contiguous DDS
publications. The simulation stamp repeated on 33 messages while the
independent clock and observer advanced. A late production-class
receiver separately showed 226.23 ms DDS delivery latency at recovery
from a 334.88 ms arm gap. During the complete persistent planning set
the already-connected receivers still had advancing arm gaps of
122.91 and 122.86 ms. The physics maximum was 121.63 ms, the observer
maximum 195.82 ms and a separate guest heartbeat interruption reached
180.14 ms. Admission remains closed at 100 ms. Tagged source data
show that controller-manager 6.10.1 passes its own ROS time to
controller updates, so its local clock-to-state timestamp path is
the next stationary measurement. The causal point has not been located.

Preserved all required independent checks and added a selectable
stationary persistent pose receiver that requires a new advancing
frame and rejects missing, duplicate or regressing data. The previously
validated independent persistent scene reader remains the preferred
candidate and the original paths are retained for rollback. The
audit located further per-cycle feedback/clock/observer lifetimes,
separate lift-state service subprocesses, and temporary pre-pickup
return readers that remain outside the stationary correction.
The redundant integrated post-return scene query was consolidated
while retaining the independent state check and both containment tests.

Both complete private plan sets passed. An additional repeat timed out
in plan-only work, and cancellation was not acknowledged after the
planning ROS context shut down. Managed shutdown succeeded. The new
watchdog latch was recorded during shutdown, bringing the pending
inventory to 40. No actuator goal, integrated qualification or
five-object planning was admitted. All 63 relevant regressions passed.
The historical diagnostics, Batch 19, demos, rollback profiles and
pre-existing local state of `boundary_checks.jsonl` remain intact.
[Subscriber lifecycle evidence and audit](experiments/cylinder_sorting/2026-12-06_subscriber_lifecycle/README.md)

## 2026-12-06 — Controller manager clock and state header trace

Verified the 19 paths in approved `c2d8b91` and pushed that exact
commit to `origin/main`. The guarded capture checked the 40 previously
pending latches. The stable VM allocation remained 6 GB and four CPUs.
Version-matched source and installed call sites show the Gazebo control
plugin supplying iteration time to the controller manager, which
instead passes its local ROS time to controller updates. The arm
controller publishes that update time in its state header.

The isolated probe observed two complete three-object private plan
sets and a separate late DDS join in a single 355-second guarded
capture. All 33,304 arm updates matched the manager's local clock,
and 12,343 lagged the physics input by up to 8 ms. The actual
manager clock was active simulated time with a dedicated callback
thread and best-effort, volatile, depth-one `/clock` subscription.
All 33,296 recorded publication headers appeared in the update trace.
The historic equal-stamp run did not recur. The longest internal
clock-application gap was 104.88 ms, with zero reads or controller
updates between its endpoints. The new trace fingerprints outgoing
feedback vectors, but the historical trace cannot determine active
measurement freshness during its repeated stamps.

The prior 226.23 ms late Python DDS delay was specific to that
receiver before callback dispatch. Three peers received the same
publication in under 0.47 ms. The earlier 180.14 ms guest heartbeat
interruption contained 20 physics steps. The current guest heartbeat
maximum was 22.77 ms. Neither prior observation establishes a
guest-wide or host cause. Full capture maxima included 123.19 ms
native arm, 122.28 ms production-class arm, 102.54 ms physics and
118.99 ms observer gaps, so the freshness gate stays closed.

Upstream open PR #3684 is a candidate acquisition-time fix. It
changes controller update time and period semantics and was not
activated. There is no supported switch identified in the installed
build. No timestamps, system libraries, controller parameters or
robot configuration were changed. All 66 relevant offline tests
passed. A dedicated mock test verified fail-closed handling when
plan-only context shutdown prevents cancellation acknowledgement.
The prior pending action was not confirmed cancelled, and the
managed shutdown and admission latch were verified independently.

All managed processes were stopped and the 41 pending latches were
preserved. No actuator goals, three-object qualification,
five-object planning or migration were attempted. Historical evidence,
Batch 19, qualified demos, rollback paths, persistent readers and
the pre-existing local state of `boundary_checks.jsonl` remain intact.
[Controller-clock evidence and correction review](experiments/cylinder_sorting/2026-12-06_controller_clock/README.md)

## 2026-12-07 — Native Ubuntu comparison preparation

Verified the 18 committed paths in `5902a92`, checked its diff and pushed
that exact revision to `origin/main` with the operator's approval. The
VM remained at 6 GB and four vCPUs. The guest reports 5,386 MiB usable RAM
and 4,095 MiB swap. No live diagnostic or motion ran, and there were no
active managed manifests. The controller clock's observed lag of up to
8 ms does not explain the historical 333 ms repeated timestamp event.
The cause of that event remains open. The installed controller and
upstream PR #3684 are unchanged.

Prepared the native Ubuntu guide with exact VM package builds, destination
dependency and overlay instructions, stock observer/progression build,
persistent readers, matched stationary cases and conditional qualification.
The original launcher resolves the canonical URDF's literal controller path
to the new overlay. Existing VM diagnostic scripts required local build
directories, observer worlds, latch lists and ARM64 binary offsets. The
portable comparison rebuilds the observer and receivers, omits binary-specific
instrumentation, and uses an independently reviewed destination registry.
All tracked assets and profiles needed by the managed headless launch were
available in the clean checkout. The optional warehouse package was absent
from the reference installation. Documentation explains its rosdep handling.

Offline check used an isolated `git archive` checkout of `5902a92` with
the new diagnostic tools. All three colcon packages and both CMake projects
built, 66 targeted tests plus six subtests passed, and the stock world,
appended observer/progression entries, controller YAML resolution, installed
mesh paths and managed launch dry run were verified. Destination apt/rosdep,
native amd64 and live plugin interfaces remain to be checked when authorized.
Keep the original 100 ms freshness, 4 mm attachment and 0.02 rad tracking
criteria, all independent protections and robot settings.

The 41 pending latch IDs match the prior review list and the latest
session `20261206T174235Z-15338`. The existing local latches, guard
records and working `boundary_checks.jsonl` remain in place. A separate
archive plus checksum and ID inventory in
`logs/native-ubuntu-source-evidence-20261207/` preserves a copy of each.
These are historical evidence. The source archive omits the managed process
registry and machine-specific build artifacts. Batch 19, qualified
demonstrations and rollback profiles are preserved. The new work is local
pending separate push approval.
[Native Ubuntu guide](experiments/cylinder_sorting/2026-12-07_native_ubuntu/README.md)
