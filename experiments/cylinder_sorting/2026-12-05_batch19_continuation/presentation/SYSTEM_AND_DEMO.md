# Robot, software architecture and demonstration

## Robot specifications

| Item | Recorded specification |
| --- | --- |
| Arm and gripper | Five rotary arm joints. The simulated four-bar gripper exposes six position-command interfaces. Physical design has a single gripper servo. |
| Physical actuator design | MG996R at J1–J3 and MG90S at J4–J5 and the gripper. User-supplied nominal unloaded speed references at 6 V are 6.98 and 13.09 rad/s respectively. |
| Mass model | Original CAD-derived model 2.462870 kg. Provisional realistic model 0.433178 kg. Its component assumptions include approximately 203 g printed mass, 205 g nominal servos and 25 g assumed ancillary hardware. |
| Payload and fixture | 20 g simulated cylinder, 20 mm diameter, 20 mm height, known-position pickup and colour-matched open bins. |
| Original arm effort attributes, J1–J5 | 10, 10, 1, 1, 1 N·m. |
| Selected simulated arm effort ceilings, J1–J5 | 1.0, 1.0, 1.0, 0.17, 0.17 N·m. |
| Simulated joint position ranges | J1 ±90°, J2 −20° to +45°, J3 ±75°, J4 ±45°, J5 ±90°, rounded from the URDF. The pickup planner applies its existing local 41.96°/42° J2 cap. |
| Frozen motion | 1.0 rad/s model ceiling, 0.30 rad/s free-space command cap, 0.60 rad/s² free-space acceleration. Gain 0.2, 100 Hz controller, 1 ms physics step and 0.020 rad tracking stop. |
| Software platform | ROS 2 Lyrical, MoveIt 2/OMPL planning, ros2_control and gz_ros2_control, Gazebo Sim with the DART backend. |

Mass estimates, model torques and nominal servos are provisional engineering
inputs. The [Batch 18A audit](../../2026-12-03_batch18a/REPORT.md) documents
the mass assumptions and gravity calculations. Loaded physical speed,
continuous torque, actual part masses, infill and mechanical travel remain
unverified.

## Software architecture and sorting flow

```mermaid
flowchart TD
    M["Frozen coordinate and colour manifest"] --> R["Recycled trial runner and identity ledger"]
    R --> V["Verify Gazebo and MoveIt scenes and saved start"]
    V --> P["Private MoveIt pickup and matching-bin carry search"]
    P --> A{"Valid path and guard admission?"}
    A -->|Yes| C["Arm and gripper trajectory controllers"]
    A -->|Rejected| H["Record abort and verify recovery boundary"]
    C --> G["Gazebo physics and live feedback"]
    G --> S["Stabilize grasp · lift · carry · release"]
    S --> T["Verify bin containment · return · scene reset"]
    T --> E["Save evidence and advance exact manifest order"]
    G --> I["Independent tracking, actuator and memory guards"]
    I -->|Fault| H
    H -->|Authorized recovery verified| E
```

MoveIt provides private planning and collision checks. The runner separately
validates interpolation and submits through the guarded action interlock.
Gazebo robot state and scene observations verify execution and the ledger
tracks each object through spawn and reset.

## Engineering problems and implemented solutions

- The original high-speed attempt crossed the joint-1 tracking limit.
  Repeating the same unloaded path at gain 0.2 reduced peak measured
  tracking error and retained the fixed detection limit.
- The original model overestimated moving mass. The alternate inertial
  model and bounded simulated effort settings provide a documented
  comparison tied to the current CAD and servo assumptions.
- Planning previously spent time gathering optional distances. Skipping
  those diagnostics on the fast path retained binary collision checks.
  Prepared carry is rechecked against the measured grasp.
- Gazebo request replies have timed out after creating objects. Unique
  identities, transaction acknowledgements, independent readbacks and
  verified stopped-host recovery prevent uncertain requests advancing the
  schedule. Fresh transport processes handled the subsequent reset requests.
- Native worker memory accumulated across older multi-trial runs. Trial
  process recycling, independent system memory guards and process RSS
  monitoring keep boundaries measurable.
- At trial 9 the return candidate violated the interpolation validation
  envelope even after the bounded recovery replan. The guard and runner
  kept the arm in its verified hold. This is a return-planning limitation
  for the frozen evaluation.

## Limitations and future work

All 20 Batch 19 samples were attempted in two segments with an operator
restart and an amended recovery cap. The reported Wilson intervals describe
that interrupted campaign. A candidate rejection is specific to the bounded
search and scene. Simulated gripper contact and projected joint reactions leave physical grip and
actuator loading to be validated. Return-path timing, scene transport and
operator recovery are the priorities before another formal campaign.
Measured hardware inertias, single-servo gripper dynamics and mechanical
joint limits remain future calibration work. Vision remains a deferred
extension of the known-position workflow.

## Startup and demonstration

From the repository root with ROS 2 Lyrical and the workspace built, use the
frozen simulation settings. If startup reports historical guard latches,
review them and pass one `--prior-stopped-guard ID` for each explicitly
authorized stopped session. Preserve the latches. The example uses the
historically qualified green-cylinder sample 14 from Batch 18E and a
fresh demonstration evidence directory. It is separate from the closed
Batch 19 trial ledger.

```bash
source /opt/ros/lyrical/setup.bash
source install/local_setup.bash
scripts/start_sim.sh --no-scene --robot-model realistic --actuator-profile provisional \
  --controller-profile gain-0.2 --performance-profile velocity-1
scripts/status.sh
export OPENBLAS_NUM_THREADS=1 SORTING_DESCENT_SCALE=.75 SORTING_FREE_ACCELERATION=.60
export SORTING_FREE_SCALE=1 SORTING_CARRY_SCALE=1 SORTING_RETURN_SCALE=1
export SORTING_PLANNING_DISTANCES=0 SORTING_EXECUTION_DISTANCES=0 SORTING_FRESH_RESET_READBACK=1
batch=experiments/cylinder_sorting/2026-12-04_batch18e
demo_dir="/tmp/frozen-green-demo-$(date -u +%Y%m%dT%H%M%SZ)"
python3 "$batch/qualify.py" prepare "$demo_dir" --sample 14
python3 "$batch/qualify.py" sort "$demo_dir" --lifts quarter --profile velocity-1
scripts/status.sh
scripts/stop_sim.sh
```

Add `--gui` to the same startup command to open the Gazebo client.
Demonstration screenshots or video still need to be captured. Actual
throughput depends on simulator and VM load. See the
[frozen experiment report](../../2026-12-04_batch18e_continuation/REPORT.md#frozen-configuration-for-batch-19)
for rollback instructions and the qualified 218.88 s reference.
