# Batch 19 experimental methodology

The fixed schedule was generated on an area-uniform annular sector using
seed 20261208. The radius was 0.140–0.155 m, azimuth 50–120° from +X toward
+Y, and center height 0.050 m. The 20-row manifest preserves the planned
order of seven red, seven green and six blue cylinders. The historical
qualification positions were separate from this schedule.

Each attempt used a unique object identity and a fresh ROS runner, with a
separate durable scene ledger. Preflight read Gazebo and MoveIt, checked
fixture and cylinder pose, colour, saved start, open gripper, controller
state, independent guard and runtime configuration. The known coordinates
fed collision-checked planning. The controller then executed pregrasp,
descent, close and stabilization, the initial 5 mm and additional 20 mm
lifts, carry, controlled release, settled-bin verification, retreat,
return and reconciliation. The command interlock and independent memory
and actuator guards stayed active.

SUCCESS requires all checks through return and reset. ABORTED marks an
attempt interrupted by bounded planning or scene/return validation.
FAILED marks a determinate sorting failure. UNATTEMPTED marks an input
whose trial was never admitted. Physical sorting is separately verified by
settled Gazebo containment. A verified sorted cylinder can accompany an
aborted protocol. Uninterrupted success is a full protocol with no recovery
or observed scene timeout or unconfirmed reply during that cycle.

Cycle wall time starts at cycle entry and ends after reset or at the recorded
failure. Simulation time is from paired Gazebo clock observations where
available. Motion action wall time sums recorded execution intervals.
Planning time uses pickup/release and carry-revalidation timers. Missing
metrics remain blank. A sampled peak measured through guard feedback can
miss shorter peaks. The two separate outcome denominators and Wilson
intervals are reported with counts. The 180 s target is evaluated separately
from success. No earlier failure was retried as an evaluation trial.

The workspace CSV includes three separately identified sources. Batch 17B
contributes older baseline-model, improved-planner outcomes with historical
bin configuration. Batch 19 contributes the frozen manifest and trial
planning results. The current private grid is a separate bounded check of
matching-bin pickup and carry. Its radius values are 0.140, 0.1475 and
0.155 m, and its azimuths are 50, 73, 97 and 120°. It uses the frozen
model and up to six distinct candidates or a 55 s checked planning budget
per position. A bounded rejection records what the planner found at that
point. Untested positions represent missing planning evidence.
