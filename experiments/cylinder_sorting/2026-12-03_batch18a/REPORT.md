# Batch 18A: provisional mass and inertia calibration

The default remains the original baseline. `scripts/start_sim.sh --robot-model realistic` selects the generated provisional mass-only profile; `--robot-model baseline` or a plain invocation uses the baseline. Both variants are derived from the existing source URDFs without copying meshes or maintaining an independent full robot description. `--no-scene` defers the usual scene restore. One simulator instance is used at a time.

## Mass budget

| Link | Baseline g | Provisional g |
|---|---:|---:|
| base_link | 704.36 | 140.00 |
| link_1 | 529.12 | 89.00 |
| link_2 | 476.45 | 95.42 |
| link_3 | 379.29 | 46.39 |
| link_4 | 118.09 | 26.43 |
| link_5 | 125.26 | 13.57 |
| gear_1 | 19.05 | 1.46 |
| finger_1 | 35.31 | 2.70 |
| guide_right | 4.00 | 0.31 |
| gear_2 | 19.61 | 1.50 |
| finger_2 | 35.31 | 2.70 |
| guide_left | 4.00 | 0.31 |
| gripper_servo_fixed | 13.00 | 13.40 |

Complete robot: 2.462870 kg baseline; 0.433178 kg provisional. The 20 g cylinder is additional when held. Full old and new COM vectors, symmetric inertia matrices and principal moments for every inertial link are in `mass_budget.csv` and `mass_audit.json`; `world`, `grasp_midpoint` and `grasp_contact` have no inertial elements. Gazebo fixed-joint conversion combines the gripper-servo fixed link into `link_5`.

The provisional category budget is 202.98 g of printed parts (including gears, fingers and guides), 205.20 g of six nominal servos, and 25 g of assumed fasteners, wiring and other mounted hardware. The latter is not a measurement. The base and link-1 printed masses (80 g and 30 g) are the user’s approximate measurements, excluding hardware. User-confirmed mounting puts MG996R bodies on base, link 1 and link 2, and MG90S bodies on links 3, 4 and 5. Nominal servo masses are 55 g and 13.4 g respectively. The one modeled `gripper_servo_fixed` link is treated as the physical gripper servo and set to 13.4 g; no additional gripper-servo mass is added. Its exact mass distribution remains unverified.

Unmeasured printed components are estimated by scaling CAD-exported baseline mass/inertia using an assumed original density of 7,300 kg/m³, PLA density of 1,240 kg/m³ and an illustrative effective solid fraction of 0.45. The resulting factor is not a measured infill fraction and assumes the original link inertia represents printed geometry; the available files do not prove that all embedded CAD hardware was excluded. Approximate ancillary fastener/wiring masses are 5 g on the base and 4 g on each arm link. Servo bodies are modeled as uniform boxes centered at their respective parent-frame joint origins; exact centers, orientations and ancillary distributions require measurement. The measured-part masses remain fixed in the 0.30–0.65 illustrative solid-fraction sensitivity: total 0.402–0.475 kg, excluding uncertainty in measured parts, servo placement, hardware and wiring.

Each printed tensor is scaled consistently with its assumed mass; servo/ancillary box tensors and parallel-axis terms are added at the estimated component centers. All generated inertial matrices have positive principal moments and satisfy the rigid-body triangle inequalities. This mathematical check does not verify the physical mass distribution. Gazebo and MoveIt source inertias agree, and independent live Gazebo component-state, MoveIt and robot-state-publisher reads matched their generated realistic models.

## Static gravitational holding torque

All figures are absolute N·m. They use recorded baseline joint configurations and a hypothetical 20 g cylinder COM at the grasp-contact frame, including before grasp for consistent comparison. Gravity torques were independently checked against finite differences of gravitational potential. The illustrative range varies only the assumed solid fraction; it is not a confidence interval.

| Configuration | Baseline J2 | Provisional J2 (0.30–0.65) | Baseline J4 | Provisional J4 |
|---|---:|---:|---:|---:|
| saved_start | 1.203 | 0.246 (0.217–0.284) | 0.053 | 0.018 |
| pre_grasp | 0.850 | 0.174 (0.153–0.202) | 0.000 | 0.000 |
| pickup_endpoint | 0.869 | 0.179 (0.157–0.207) | 0.000 | 0.000 |
| first_lift | 0.850 | 0.175 (0.154–0.203) | 0.003 | 0.001 |
| full_lift | 0.754 | 0.154 (0.136–0.179) | 0.020 | 0.005 |
| release_blue | 1.030 | 0.214 (0.190–0.247) | 0.040 | 0.010 |
| release_green | 0.846 | 0.173 (0.152–0.201) | 0.005 | 0.001 |
| release_red | 0.814 | 0.165 (0.145–0.192) | 0.036 | 0.010 |
| carry_mid_green | 0.807 | 0.162 (0.142–0.188) | 0.017 | 0.005 |

Across these selected loaded configurations, the peak absolute static estimates for joints 1–5 are respectively 0.000010, 1.202835, 0.759053, 0.052969 and 0.147937 N·m for the baseline, and 0.000002, 0.245773, 0.155482, 0.018300 and 0.038882 N·m for the provisional model. These are maxima over the recorded configurations, not a complete workspace search.

All five joint values, unloaded comparison, exact input configurations and calculation assumptions are in `gravity.json`. The user-supplied nominal stall references are approximately 1.079 N·m for MG996R at 6 V and 0.177 N·m for MG90S at 4.8 V; these are not continuous safe torques. The baseline saved-start J2 estimate exceeds the stated nominal stall reference, while the provisional estimate is lower, but neither establishes physical feasibility: inertia, acceleration, friction, wiring, servo supply, actual torque curves and duty cycle are unverified.

## Actuator audit

The installed `ros-lyrical-gz-ros2-control` package reports version 3.0.9; the running Gazebo process loaded DART physics `libgz-physics-dartsim-plugin.so.9.5.2`. Runtime inspection showed all five arm and six simulated gripper joints expose claimed **position** commands and position/velocity state interfaces; no effort state interface is currently exposed. `/controller_manager` reported `enforce_command_limits=true`, and `/gz_ros_control` reported `position_proportional_gain=0.1`.

The [matching gz_ros2_control 3.0.9 source](https://github.com/ros-controls/gz_ros2_control/blob/3.0.9/gz_ros2_control/src/gz_system.cpp) computes a velocity target from position error and writes `JointVelocityCmd`; its position branch does not explicitly clamp a motor torque or velocity there. The [Lyrical documentation](https://control.ros.org/lyrical/doc/gz_ros2_control/doc/index.html) describes the same position-to-velocity behavior. Controller-manager command limiting is enabled, and MoveIt plans with configured limits, but effective enforcement of Gazebo-side velocity and effort limits by the complete DART/control stack was not experimentally established. Do not regard this as verified actuator saturation.

The same source reads `JointTransmittedWrench` and projects it on the joint axis when an effort state interface is configured. A future isolated test can expose those states or a Gazebo wrench sensor, compare static readings with the gravity calculation, then apply known loads and inspect saturation. It must verify signs, frame conventions, constraint forces and actuator-only torque before interpreting readings. The current six gripper position commands are simulation control interfaces, not evidence of six physical servos. A future single-servo coupled linkage model and provisional 1.0 N·m (J1–J3) / 0.17 N·m (J4–J5) tests should remain separate from this mass-only profile. No effort limit, velocity limit or controller gain was changed.

## Planning and qualifying validation

Private generated-model pickup-and-carry planning passed samples 8, 14 and 16. The live MoveGroup was still the baseline during those offline checks; the collision geometry and constraints were verified identical, while private collision checks used the generated realistic robot model. Offline URDF parsing, SDF conversion and inertia/geometry checks passed. The realistic simulator subsequently started headlessly, and live runtime Gazebo, MoveIt and robot-state-publisher inertia readbacks matched the generated descriptions. Ten seconds of stationary feedback showed arm drift below 1e-12 rad and gripper drift 0.000079 rad; all required controllers were active.

One realistic qualification used the previously successful green sample 14, under a fresh unique cylinder ID. It completed pickup, verified grasp, both lifts, carry, release and settled containment, retreat, return and cylinder removal. No hardware was commanded.

| Measurement | Baseline pilot sample 14 | Realistic qualification |
|---|---:|---:|
| Full protocol | SUCCESS | SUCCESS |
| Arm peak tracking error rad | 0.012674 | 0.012674 |
| Closure peak tracking error rad | 0.034365 | 0.034109 |
| Settled jaw gap mm | 19.9145 | 19.8877 |
| Grasp settling time s | 0.740 | 0.715 |
| Closure cylinder XY drift mm | 0.1029 | 0.0907 |
| First lift mm | 5.002 | 5.000 |
| Total lift mm | 24.987 | 24.984 |
| Release error mm | 0.0198 | 0.0229 |
| Grasp hold time s | 108.86 | 115.81 |
| Cycle wall time s | 310.60 | 350.24 |

These are single runs with different runtime histories, not a statistical or hardware comparison. Physical contact feedback was not measured; geometric contact and cylinder motion were monitored. The realistic runner peaked at 224.7 MiB RSS and sampled available system memory stayed above 2,486 MiB; no memory stop fired. Final independent status showed active controllers, open gripper, no attachment or cylinder, synchronized fixtures and 0.000361 rad saved-start error. The realistic simulator is currently running; the next plain startup still selects baseline.

Exact live Gazebo component masses and tensors are in `runtime_realistic.json`; fixed-joint lumping accounts for the absent separate fixed-servo link in Gazebo. `qualification.json`, `qualification_result.json`, and the evidence archive preserve the full trace, scene reset, memory and candidate planning records. This one qualification does not validate the unmeasured mechanical masses, true servo torque limits or physical hardware safety.

## Proposed isolated actuator test implementation

In a separate future experiment, preserve the baseline launch and introduce a selectable test-only control configuration that exposes joint effort state or a Gazebo joint wrench without changing the mass-only profile. First compare static readings, joint axes, signs and reference frames against the saved gravity calculations with and without a known payload. Log commanded position, velocity, transmitted wrench and controller state at synchronized timestamps. Inspect whether the readings include constraint and transmission forces. Next apply bounded known loads to a stationary test joint and compare measured response with commanded effort, recording whether the existing position-to-velocity interface actually saturates. If it does not, evaluate an explicitly effort-limited controller or actuator plugin in a separate simulation configuration; do not represent changing the URDF effort tag alone as proof of enforcement. Test the provisional 1.0 N·m and 0.17 N·m ceilings only as sensitivity cases, with a single-actuator coupled gripper model addressed separately. No such test or controller change was performed in Batch 18A.
