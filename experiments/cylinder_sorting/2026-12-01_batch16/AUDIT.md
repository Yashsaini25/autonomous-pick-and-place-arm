# Batch 16 preliminary audit

## Continuation on 2026-12-02

This is still an incomplete wrapper, not authorization to run it. The
stabilization path now checks measured cylinder pose, upright orientation
and collision with intended finger contact permitted; unit-style mocks
exercise acceptance, orientation rejection and contact permissions. A failed
first lift now enters the common recovery path, which reserves a persistent
batch-wide recovery count before attempting recovery, including qualification.
Mocks verify that a fourth reservation is refused. Trial records now include
available memory at entry and exit when a cycle object is constructed.
The mocks do not establish end-to-end collision safety, complete trial
recording, interruption recovery, or memory enforcement during blocking
planning. Complete and validate those before any sorting motion.

The earlier kernel global-OOM log recorded two simultaneous Python processes
at approximately 2.4 and 1.7 GiB resident, with swap exhausted. Their command
lines were not captured in that log. One historical Batch 15 run's available
memory dropped from 2414.5 to 2255.3 MiB over five 30-second intervals;
this single interrupted run does not identify sustained growth across trials.

The VM and Gazebo were restarted by the operator. No Batch 16 simulator
motion or scene changes have been commanded in this audit. A read-only
snapshot found the cube scene in Gazebo and MoveIt, matching XYZ positions,
no attached objects, and no sorting cylinder or sorting fixtures. All three
controllers were active. Arm joints in order 1–5 were (0.09984446,
0.06042070, -0.06140377, 0.00068305, 0.00083037) rad. Gripper joints in
the order used in Batch 15 were (-0.00017537, approximately 0, -0.00016218,
approximately 0, approximately 0, -0.00002919) rad. Saved-start error was
0.000900 rad. Available memory was approximately 2603 MiB. This snapshot
will become stale and must be repeated before restoration.

## Closure evidence

Batch 15 saved an aggregate peak of 0.034328 rad across 73 feedback
samples; at the 23 mm event the recorded gap was 22.681267 mm. The reported
trip was 0.014545 rad, but the record contains no synchronized trajectory
samples at the trip. The 22.681267 mm is the switch gap, not necessarily
the trip gap. The target joints were (-0.83808824, 0.83808824,
-0.82007268, 0.83646957, 0.83727083, -0.83127152) rad. After cancellation,
the endpoint errors against that final target were (0.05010825, -0.05010825,
0.04902921, -0.05001861, -0.05006865, 0.04970141) rad; these are not
instantaneous path tracking errors at the trip. Commanded and measured
joint positions at the trip, individual tracking errors, modeled finger
distances, cylinder pose and error trend at the trip were not recorded.
Actual physical contact cannot be established from the available record.

Batch 10's earlier closure had the same target, a 0.034430 rad aggregate
peak, and a 22.763989 mm switch gap. Its controller completed, but the
then-current endpoint guard stopped it. Batch 12 subsequently verified the
same grasp with a 19.905609 mm gap and maximum settled error 0.002245 rad,
then lifted it; it was not a complete sorting cycle. The comparison does
not reconstruct Batch 15's unrecorded trajectory or establish contact.

## Wrapper audit and next steps

The pre-existing untracked Batch 16 wrapper is not approved for motion by
this audit. Its mock scripts ran, but `unittest discover` reported zero
unittest cases: those files execute assertions at import. In particular,
`test_logic.py` calls its aggregate peak check a trace replay even though
the source record has no synchronized closure trace. This is not sufficient
evidence that the required replay or full safety validation passed.

The stabilization code does not yet verify unexpected collision against
the actual cylinder pose during the stability window, nor explicitly check
cylinder orientation. The automatic recovery counter does not account for
qualifying-cycle recovery across the batch, and recovery and trial records
need interruption and failure-path validation. The requested per-phase
reporting and closure-timeout coverage also need auditing. Fix and test these
paths, preserve all mandatory stops, and verify the actual cylinder is in
collision validation during recovery before restoring the cylinder scene.
Only after all required checks pass should the approved simulated recovery
and qualifying cycle run. Batch 16 changes require user approval before
pushing.
