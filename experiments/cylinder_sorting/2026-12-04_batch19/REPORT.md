# Batch 19 randomized Gazebo reliability evaluation

## Disposition

The formal evaluation stopped after **9 of 20 attempts**. Five completed the
full protocol, four were aborted and eleven were unattempted. Seven cylinders
were verified settled in their intended bins in Gazebo. The four authorized
recoveries were consumed. The final return recovery repeated the planner's
velocity or acceleration validation rejection before sending motion. No
trial was repeated. The exact remaining schedule is trials **10–20**, with
coordinates and colours preserved in the [per-trial CSV](presentation/trials.csv).

The qualified Batch 18E model revision 230a1bd was pushed before the
evaluation. This batch used the 1.0 rad/s profile, Gazebo position gain 0.2,
100 Hz controller, 1 ms physics step, realistic mass and provisional effort
limits. It retained the default gripper, position limits, 0.02 rad hard
tracking limit, collision validation, guard, interlock and memory stops.
No motion settings or rollback profiles were changed.

## Outcomes and 95% intervals

| Measure | Verified count | Rate | Wilson 95% CI |
| --- | ---: | ---: | ---: |
| Valid pickup-and-carry planning | 7/9 | 77.8% | 45.3–93.7% |
| Physical sorting across all attempts | 7/9 | 77.8% | 45.3–93.7% |
| Physical sorting among determinate attempts | 7/7 | 100.0% | 64.6–100.0% |
| Complete protocol across attempts | 5/9 | 55.6% | 26.7–81.1% |
| Uninterrupted protocol across attempts | 5/9 | 55.6% | 26.7–81.1% |
| Complete protocol across the full schedule | 5/20 | 25.0% | 11.2–46.9% |

Two physical outcomes were unknown because planning finished without a valid
path and no sorting motion started. There were zero determinate physical
failures. Aborted and unknown attempts remain in the primary denominators.
The 5/20 measure describes schedule completion through the stop. The
conditional 7/7 estimate describes the observed determinate subset. The
fixed order and early stop limit generalization to the rest of the workspace.

| Cycle duration on the five complete trials | Mean | Median | Minimum | Maximum | Sample SD |
| --- | ---: | ---: | ---: | ---: | ---: |
| Wall seconds through reset | 170.28 | 177.99 | 146.37 | 189.77 | 19.38 |
| Simulated seconds | 140.69 | 145.09 | 123.99 | 153.42 | 13.77 |

Three complete cycles met the 180 s wall-time target. The duration statistics
use complete cycles with comparable endpoints. Aborted elapsed durations,
including the pre-motion planning rejections, are listed in the trial CSV.
Peak measured arm speed was 0.312 rad/s and peak recorded action tracking
error was 0.01247 rad. Per-joint projected reaction and memory samples are
provided in the CSV. Projected wrench is a simulated joint reaction.

## Failures and recovery

| Trial | Physical sort | Protocol | Event and recovery |
| --- | --- | --- | --- |
| 1 | Success | Aborted | Gazebo spawn reply for trial 2 timed out. Both scenes independently showed the intended unique identity. Recovery 1 retired that identity after terminating its old service hosts, then verified a new identity at the same trial 2 coordinates. |
| 6 | Unknown | Aborted | Five private pickup-and-carry candidates exhausted before motion. Recovery 2 verified the safe boundary and prepared trial 7. |
| 7 | Unknown | Aborted | Seven private pickup-and-carry candidates exhausted before motion. Recovery 3 verified the safe boundary and prepared trial 8. |
| 9 | Success | Aborted | The staged-return transit plan failed the interpolated velocity or acceleration replay. Recovery 4 independently verified the open stationary arm, settled cylinder, matching collision scene and healthy guard; its bounded replan returned the same rejection. No return motion was commanded. |

For trials 2 onward, Gazebo reset mutation requests used fresh transport
processes, preserving the one-shot exact-ID request, acknowledgement and
scene readbacks. All trial outcomes were recorded before the next worker
started. Trial 9 was held at its verified release pose, with the green cylinder
in the green bin and no attachment. The validation rejection was reached
before motion admission. The remaining recovery budget was exhausted.

See the [methods and evidence index](presentation/README.md) for the bounded
workspace grid, original sample data, charts, specifications and simulator
demonstration instructions.

## Bounded workspace feasibility

The map records 49 distinct coordinates. The older Batch 17B panel contains
15 valid private plans and two rejections using its original simulation
configuration. The randomized manifest panel contains seven valid trial
plans, two bounded rejections and eleven untested positions. A further
twelve private plan-only checks used the frozen Batch 19 runtime with the
live arm held at its release pose and planning start set to saved start
in the private scene. Ten passed and two were rejected. No arm motion,
gripper motion or live scene modification was requested by those checks.
The coordinate CSV differentiates simulated physical containment observed
during the randomized trials from all private planning-only results.

The final independent readback after the grid again showed the release pose
and the settled green cylinder, with matching fixtures and no attachment.
The managed simulator was shut down and host process inspection found no
remaining Gazebo, MoveIt or controller-manager process. The loaded physics
plugin was DART 9.5.2. The [evidence archive](evidence.tar.gz) preserves the
exact stopped state, attempt journals, planning scenes, raw traces and guards.
Process command lines were excluded from the memory evidence.
