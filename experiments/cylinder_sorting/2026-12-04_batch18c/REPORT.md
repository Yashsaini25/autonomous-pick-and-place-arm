# Batch 18C — single-servo gripper investigation

Batch 18B is provisionally qualified, preserving the original aborted attempt and the successful retry. The arm effort feedback is projected reaction wrench, not direct motor torque; planning-cancellation acknowledgement was unconfirmed in one test despite verified physics pause; no physical actuator validation has occurred. Commit `249c053` was pushed and verified. The qualified simulator was read back stationary, open, without a cylinder or attachment, then stopped through the registered script before the isolated test. One simulator ran at a time. The isolated simulator exited; no production robot or physical hardware was commanded.

## Mechanism and kinematics

The active Gazebo URDF and `controllers_fourbar_test.yaml` position-command six gripper joints independently. `gripper_fourbar.py` instead describes one scalar closure angle, equal-and-opposite 1:1 gear positions (`gripper_joint_1 = -theta`, `gripper_joint_2 = +theta`) and solves the four other joint positions from circle intersections for each side. The existing `robot_fourbar_physics_test.sdf` contains two additional loop-closure revolutes, but it is not the active model. A likely direct drive is `gripper_joint_1` (right gear); the drive-shaft/gear connection is not proven by the URDF. The actual motor-to-gear engagement, passive pivots, backlash, joint friction and physical loop closure require the original SolidWorks assembly and constituent parts or a dimensioned linkage/gear drawing plus photos of the assembled servo shaft. Targeted workspace and review-folder searches found no original CAD assembly or STEP files; an attempted broad home-directory search was stopped, so this is not an exhaustive claim about the whole machine.

`geometry.csv` and `geometry_metrics.json` use the existing four-bar solver, active MoveIt finger boxes and the selected Batch 18B retry grasp configuration. They are modeled geometry, not physical measurements. At a 20 mm projected gap, the estimated closure angle is 0.83305 rad (47.73°), with `gripper_joint_1 = -0.83305 rad`, and the local gap derivative is −58.22 mm/rad. The inner face derivatives are +30.93 and −27.29 mm/rad; their magnitude imbalance is about 6.25% and the modeled midpoint moves about 1.82 mm/rad along the selected axis. This is not proof that the real fingers are asymmetric: collision-box placement and the assumed four-bar linkage contribute. The solved dependent joints are nonlinear: best linear fits across the modeled range leave up to 0.00476 rad residual, so simple constant multipliers do not exactly implement the existing four-bar solver.

## Force estimate and reduced-order implementation

`reduced_gripper.py` implements a one-coordinate offline model: all six angles derive from one input, the virtual-work Jacobian maps arbitrary joint loads back to one generalized load, and a scalar servo clips its **single** generalized torque to the configured 0.17 N m. Five focused tests cover gear directions, finite-difference geometry, virtual work, single-input clipping and an opposing-load/contact illustration. This is not connected to Gazebo and does not impose constraints or actuate the production robot.

Under ideal, quasistatic, symmetric, frictionless linkage assumptions, virtual work gives approximately `N = |tau / (dg/dtheta)|`, or **2.92 N normal force per finger** at the modeled 20 mm gap for 0.17 N m. With a 30 mm reference lever this corresponds to a dimensionless reference ratio about 0.515. These are theoretical values at nominal stall-like torque, not safe continuous force and not measured contact force. For a 20 g payload, an illustrative equal-contact static balance requires N = mg/(2 mu): about 0.491, 0.196 and 0.098 N per finger for assumed mu = 0.2, 0.5 and 1.0 respectively, before acceleration, asymmetry and safety margins. The existing cylinder SDF specifies 0.02 kg, 20 mm diameter and an empty `<ode/>` friction element; the effective DART contact coefficient is not established by that file. The finger collision elements do not specify a verified friction coefficient.

`contact_illustration.py` integrates one generalized coordinate against a hypothetical symmetric compliant pad model. With assumed 10,000 N/m pad stiffness per finger, 0.002 kg m² effective inertia and arbitrary illustrative servo gains, it numerically settles at about 19.58 mm and 2.10 N modeled normal force while the scalar servo torque remains capped at 0.17 N m. Peak modeled contact force can exceed the static virtual-work estimate due to stored kinetic energy and the assumed spring. These are explicitly invented test parameters and no cylinder, force sensor or real Gazebo contact was measured; the result cannot validate the physical gripper.

## Installed coupling behavior and blocker

An isolated two-joint SDF (`mimic_probe.sdf`) was parsed successfully and run headlessly under the installed `libgz-physics-dartsim-plugin.so.9.5.2`, verified from process mappings. The driver moved 1.479 rad while the unactuated follower moved 0.000 rad. Gazebo logged: `Attempting to create a mimic constraint ... chosen physics engine does not support mimic constraints, so no constraint will be created.` `mimic_probe_verified.json` records the test, including memory above 2.95 GiB; the test server was stopped. This demonstrates the installed engine behavior for the tested mimic constraint, not every possible closed-loop implementation.

The matching [gz_ros2_control 3.0.9 source](https://github.com/ros-controls/gz_ros2_control/blob/3.0.9/gz_ros2_control/src/gz_system.cpp) implements mimic following by writing a velocity command to the follower. Therefore a ros2_control mimic declaration alone is not evidence of a passive bilateral mechanical constraint or a single shared actuator torque budget. The installed SDF test contains four-bar closures but does not establish a power-conserving 1:1 gear connection between the two sides. Switching the production physics engine or silently using velocity-driven followers would invalidate this batch's configuration and force-fidelity objectives.

## Force-only Gazebo benches

Commit `bc31a14` was pushed and verified before the continuation. The experiments used isolated headless Gazebo Sim 10.5.0 and the installed DART engine (`libgz-physics-dartsim-plugin.so.9.5.2`). No bench ran concurrently with another Gazebo server. Neither plugin uses position or velocity commands, position resets, or payload attachments. There is no ROS gripper action or production arm in either bench.

### Parallel-jaw reduction

The rail model projects the original aperture and midpoint motion onto two physical prismatic pads. Its single servo coordinate is inferred from their measured total travel. If `h = -dg/dtheta`, the motor contributes `tau/h` to each rail and their summed instantaneous power is `tau * theta_dot`. The command is clipped once at ±0.17 N·m. A bounded spring-damper acts in the relative-position coordinate, with the derivative of the nonlinear midpoint included in its force mapping. This allows unequal loading to both displace the relative coordinate and backdrive the servo. The bench uses illustrative rail inertias and passive compliance. It retains the cylinder's production 20 g mass, 20 mm diameter, inertia and empty ODE friction element.

| Case | Measured result |
| --- | --- |
| Unloaded closure and reopening | Settled gaps 4.9445 mm closed and 55.3947 mm open. Peak error in relative jaw displacement 0.0044 mm. |
| 1 N opposing load per rail | Settled gap 17.307 mm at 0.05925 N·m commanded torque. |
| 4 N opposing load per rail | Backdrove to 42.628 mm at the 0.170 N·m command ceiling. |
| 2 N opposing load on one rail | Settled gap 17.642 mm and peak relative linkage error 0.983 mm. |
| Centered cylinder | Gap 19.9998 mm, 0.13452 N·m command and 2.154/2.140 N pad normals from simulated contact wrenches. Cylinder moved about 0.0032 mm laterally. |
| Cylinder initially offset 6 mm | Settled at 19.9998 mm with approximately 2.086/2.218 N pad normals. The cylinder moved about 5.97 mm, outside the existing 0.5 mm allowed pickup drift. |
| Tangential retention | Upward input reached 4.25 N with the jaws closed, and cylinder rise stayed below 0.001 mm. The open-jaw control rose 5.97 mm after applying 0.40 N and cutting the load at 3 mm. This is retention in a fixed rig using the installed contact settings. |

Motor torque in these results is the commanded generalized input. Normal forces are projections of Gazebo's per-contact wrench outputs; the ideal 2.92 N estimate is a separate virtual-work calculation at the full torque ceiling. The pull test does not identify an effective friction coefficient or reproduce acceleration of the moving wrist. The friction coefficient remains unverified for DART and for the actual pad material. The 0.17 N·m value is a provisional MG90S reference, not a safe continuous torque rating.

Over the stepped load case, reducing the timestep from 1 ms to 0.25 ms reduced peak finite-step motor-to-rail work mismatch from 1.567 to 0.400 mJ and the accumulated positive spring work-plus-potential residual from 0.130 to 0.031 mJ. The final rail work-balance residual fell from 5.914 to 1.415 mJ. The balance does not model all integration losses and stop impulses. The refinement demonstrates timestep sensitivity and does not prove exact passivity. The early high-damping rail prototype oscillated and was excluded from the final settings.

The parallel jaws preserve projected gap and midpoint, which shifts 1.75 mm from open to the 20 mm aperture at the reconstructed grasp. They omit about 19.17 mm and 16.70 mm of transverse pad displacement and 0.09° and 1.02° of pad rotation. That changes the collision sweep and the location of potential contact. The rig cannot substitute for the original six-joint positions in the production grasp checks. Matching aperture alone does not qualify this geometry as a replacement.

### Original rotary geometry on a fixed wrist

The rotary bench extracts the gripper from the qualified Gazebo description with its realistic mass overlay, fixes link 5 at the recorded Batch 18B grasp orientation, and places the production cylinder at the recorded pickup position to printed precision. Five passive compliant coordinates follow the existing nonlinear four-bar table. The plugin applies each capped spring-damper force to its follower and the corresponding gradient-transpose reaction to the motor joint. Only the servo contributes powered effort. The bench logs positive integration residual and damping work separately. The motor clips at ±0.17 N·m, but the internal constraint forces are separate from that motor input.

The bench uses a linear two-second ramp to the prior endpoint, rounded to 0.83809 rad. The table compares tracking against the corresponding six-joint four-bar targets. A reported stable window checks the existing gap, position error, displacement and time thresholds in the isolated trace. It does not include the production collision or arm-tracking checks.

| Rotary setting | Peak active closure error with cylinder | Gap at 3 s | First stable window begins | Retention |
| --- | ---: | ---: | ---: | --- |
| 0.15 N·m/rad constraint stiffness, 0.8 N·m/rad motor gain | 0.12282 rad | 20.0345 mm | 3.112 s | No applied pull |
| 1.5 N·m/rad constraint stiffness, 0.8 N·m/rad motor gain | 0.06968 rad | 19.9134 mm | 2.677 s | No applied pull |
| 1.5 N·m/rad constraint stiffness, 1.6 N·m/rad motor gain | 0.03769 rad | 19.9157 mm | 2.427 s | Slipped under 0.220 N upward |

The first two settings exceeded the unchanged 0.06 rad active-gripper tracking threshold. The final setting passed the isolated closure tracking and numerical stabilization checks with the cylinder seated. At 3 s, the command was only 0.00129 N·m and the pad wrench normals were about 0.01385 and 0.00478 N. The cylinder rose 3.119 mm from its reference pose under 0.220 N upward input, only 0.0238 N above its own weight. The load was cut at 3 mm displacement. Thus the retained geometry and calibrated closure setpoint produced insufficient clamping for this transmission and servo law. This is not evidence that the physical MG90S reached its torque limit. The final test's peak motor command throughout closure was 0.05004 N·m and its accumulated positive spring integration residual under the pull was about 4 µJ.

The rotary bench did not make the production wrist dynamic, so joint-5 reaction wrench cannot be inferred from it. Both benches omit the production controller and guard integration and have no full pickup/lift/carry trajectory. They were isolated behind the existing memory watchdog. The lowest sampled available memory across the final benches was 2962 MiB; the watchdog did not warn or stop.

## Disposition and next measurements

**Batch 18C is deferred.** The force-only parallel-jaw reduction demonstrates a shared torque command, load response and free-cylinder contact, but changes the finger collision sweep. The force-only rotary reduction preserves the finger geometry and can track the closure, but failed the cylinder retention check. No single-servo startup profile was enabled, no production arm trajectory or sorting cycle ran, and no hardware was commanded.

A future simulation implementation should keep the existing swept geometry, measure force through both branches of the linkage and model the servo's contact preload or compliance without changing the torque ceiling. Before proceeding to a moving wrist, require the same start and closure setpoints to pass a repeatable bilateral contact and tangential retention test, with the six measured joint states, wrench data and force/work budget traced together. Then repeat on the production wrist with projected joint-5 wrench and the current interlock. The sampled wrench remains a reaction measurement. An installed engine change or a full source rebuild was outside this continuation.

When the parts are assembled, first identify the driven gear and verify rotation direction, backlash and free finger travel using a powered-off linkage. Under separate hardware authorization, measure servo angle against left/right jaw position and midpoint at low speed and measured supply voltage. Then measure pad normal force with a force gauge, record servo current and supply voltage, and check pull-out force with a suspended or otherwise restrained 20 g cylinder. Use short load applications and record any slip, deflection and heating. Those measurements will distinguish the transmission, friction and servo characteristics that are uncertain in these benches. No physical axis range or continuous torque rating follows from these tests. Independent speed or vision work can use the qualified Batch 18B profile under its own authorization.

## Reproduction and rollback

The three qualified startup options remain unchanged. Use `scripts/start_sim.sh` for the baseline, `scripts/start_sim.sh --robot-model realistic` for the qualified mass-only model, or `scripts/start_sim.sh --robot-model realistic --actuator-profile provisional` for the qualified arm profile with the existing six-command gripper. The calibrated startup still uses the existing prior-stopped-guard checks and exact session IDs. The stopped simulator and historical latches were preserved. The experimental plugins are absent from those launch paths.

Build and run the isolated benches from the workspace root with the installed ROS/Gazebo environment sourced, and with all production simulator servers stopped:

```bash
batch=experiments/cylinder_sorting/2026-12-04_batch18c
cmake -S "$batch/single_actuator" -B /tmp/batch18c-build
cmake --build /tmp/batch18c-build -j2
python3 "$batch/single_actuator/run_bench.py" /tmp/batch18c-build/libsingle_actuator.so /tmp/gripper-rails
python3 "$batch/single_actuator/run_bench.py" /tmp/batch18c-build/libsingle_actuator.so /tmp/gripper-rails-fine loads --step .00025
python3 "$batch/single_actuator/run_rotary.py" /tmp/batch18c-build/librotary_linkage.so /tmp/gripper-rotary rotary_unloaded rotary_contact rotary_pull --stiffness 1.5 --position-gain 1.6
```

`single_actuator/evidence.tar.gz` contains compressed synchronized trace, world and watchdog evidence for the six rail cases, the refined load case and the rotary comparisons. Memory records omit process-command fields. The adjacent JSON summaries tabulate the trace results. Recorded world plugin paths preserve the original evidence paths. The runners generate new paths and world files on a repeat.
