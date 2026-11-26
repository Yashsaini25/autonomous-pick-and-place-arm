# Fixed yaw and offset follow-up

The [schedule](schedule.csv) was logged before the first pose request.
The wrapper checks its SHA-256 before running. It uses the same measured
pickup, 0.025 rad pre-close, 23 mm switch-over, 0.06 rad closure guard,
and staged return as the earlier ten-cycle batch.

## Read-only reconstruction of the earlier batch

The selected pickup candidate was matched to the jaw yaw recorded at
the grasp. Pad angles and edge distances are from that candidate.
Transit travel and descent tilt were reconstructed from the stored
controller reference with the robot's original kinematics.

| Prior cycle | Jaw yaw (°) | Cube minus jaw yaw (°) | Max pad angle (°) | Min edge (mm) | Transit travel (mm) | Descent tilt (°) | Preview / executed-plan min clearance (mm) |
| --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| 1 | −1.980 | −1.500 | 1.593 | 4.182 | 229.9 | 0 | 2.287 / 2.647 |
| 2 | −3.060 | +1.500 | 2.512 | 2.126 | 221.1 | 0 | 0.644 / 0.647 |
| 3 | −2.000 | 0.000 | 1.030 | 6.980 | 227.5 | 8 | 2.033 / 1.668 |
| 4 | −3.010 | 0.000 | 1.030 | 6.977 | 245.4 | 0 | 1.595 / 2.813 |
| 5 | −2.220 | 0.000 | 1.030 | 6.980 | 211.6 | 0 | 15.770 / 10.417 |
| 6 | −2.800 | 0.000 | 1.030 | 6.976 | 222.5 | 0 | 0.486 / 0.377 |
| 7 | −1.770 | 0.000 | 1.030 | 6.983 | 437.8 | 0 | 0.808 / 2.603 |
| 8 | −1.770 | −1.500 | 1.593 | 4.176 | 203.0 | 0 | 1.976 / 12.189 |
| 9 | −2.420 | 0.000 | 1.030 | 6.979 | 278.4 | 0 | 15.770 / 1.313 |
| 10 | −2.640 | 0.000 | 1.030 | 6.978 | 227.3 | 8 | 1.710 / 1.750 |

All grasps used the +X face. The pad-angle benchmarks separated cycle
2 from the other nine in this sample. The exact edge-distance
benchmarks did not. Cycle 2 was at 2.126 mm, above 2.1 mm, and the
successful cycles 1 and 8 were at 4.182 and 4.176 mm, below 4.2 mm.

Cycles 5 and 9 had aligned jaws and near-vertical descents, as did
several low-clearance cycles. Their high preview minima match the
roughly 15.77 mm descent clearance. On the executed routes, the
reconstructed minimum occurred during transit in every case. In
particular, cycle 9 took a lower transit with about 1.3 mm modeled
clearance. The planner does not fix the transit route from cube pose
alone. The exact waypoint sequences for the earlier plan-only previews
were not archived. The executed route reconstruction and scalar
preview records establish the contrast without recovering the
intermediate shape of the two high-clearance preview transits.

Cycle 2's sample nearest a 22.9 mm jaw gap was the switch sample at
22.862 mm. Both pads were separated from the cube. The closest
pad-to-cube distances were 1.164 mm for `finger_1` and 1.300 mm
for `finger_2`. In cube-local coordinates the nearest cube points
were (+10, −10, −2.88) and (−10, +6.23, +3.43) mm, respectively.
At first detected cube movement, at 20.409 mm jaw gap, the gaps were
0.00207 and 0.00058 mm. The nearest points were on the +X/−Y edge
and inside the −X face. The first sampled box overlap was at 20.346 mm
jaw gap, at essentially the same locations. These are geometric
estimates from the recorded poses, with first movement used as a
contact proxy. [Reconstructed routes and pad geometry](prior_batch_geometry.json)

## Follow-up outcomes

| Case | Setup yaw (°) | Selected jaw yaw (°) | Transit travel (mm) | Min planned approach clearance (mm) | First rise (mm) | Outcome |
| --- | ---: | ---: | ---: | ---: | ---: | --- |
| 1, exact repeat | −1.56 | −3.06 | 221.26 | 0.673 | 0.02172 | Failed lift, reset passed |
| 2, exact repeat | −1.56 | −3.06 | 221.18 | 0.653 | 0.02170 | Failed lift, reset passed |
| 3 | −1.00 | −2.50 | 221.83 | 0.146 | 0.01604 | Failed lift, reset passed |
| 4 | −1.30 | −2.80 | 221.19 | 0.347 | 0.01911 | Failed lift, reset passed |
| 5 | −1.80 | −3.30 | 221.16 | 0.833 | 0.02402 | Failed lift, stopped during return |
| 6 | −2.20 | | | | | Unstarted |
| 7, nominal XY | −1.56 | | | | | Unstarted |
| 8, opposite corner | −1.56 | | | | | Unstarted |

Cases 1–6 used (+0.97, +0.98) mm XY, case 7 used (0, 0), and case 8
used (−0.97, −0.98). Five cases reached the first-lift measurement
and all five missed the 4 mm minimum. The planner chose +X and a
−1.5° heading adjustment every time. Peak pad angle ranged from
2.511 to 2.513° and the minimum planned finger-edge distance was
about 2.126 mm throughout. The monitor switched normally and never
tripped. All nine setup or reset pose replies were confirmed and
independently verified. A live return replan or speed fallback
was never needed before the stop.

Cycle 2 of the earlier batch and both exact repeats failed with
first rises of 0.02169, 0.02172, and 0.02170 mm. The exact repeats
had closely matching transits, headings, and vertical descents.
The other attempted yaws also failed. This reproduces the
positive-corner failure over the sampled yaws without separating
offset from the grasp geometry the planner selected. Neither
position control ran and no materially different route was tested
at the identical failing pose.

In case 5, the gripper reopened and the 40 mm retreat succeeded.
Feedback then stopped during the OMPL return. The controller
acknowledged cancellation and the batch stopped with final action
status 5. The cause of the feedback interruption is unverified.
The last recorded return tracking peak was 0.012862 rad.
[Stop record](stop.json)

The read-only stopped-state check found the gripper open within
0.000176 rad of zero and the arm 0.099606 rad from the saved start.
The cube was seated at (0.071509196, 0.142017922, 0.049999975) m,
yaw −3.222370°, just 0.084797 mm from its case setup. The scene poses
were stable during the readback. The cube and arm have not been
reset after case 5. [Stopped-state readback](stopped_readback.json)

Over four completed cycles, full-pick and pick-and-place success
were 0/4, each with Wilson 95% interval 0–48.99%. The fifth first-lift
failure is recorded separately because its cycle did not complete.
No placements were performed. The detailed table includes measured
pose changes and timings with and without the accelerated controller
calls. [Per-case results](summary.csv)
