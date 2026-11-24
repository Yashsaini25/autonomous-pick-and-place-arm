# Pre-grasp no-contact closure

The saved transit completed. MoveIt found no contacts at the saved
closure target or mechanical full-close. The sampled closure retained
at least 23.237 mm of modeled finger clearance from the cube. The first
closure stopped at 1.722 s of simulation time after `gripper_joint_1`
crossed 0.3 rad. Cancellation was acknowledged. Reopen, repeat, and the
staged return were skipped after the stop.

- [Six-joint controller trace](run1_joint_trace.csv) and [Gazebo pad link poses](run1_pad_poses.csv).
- [Derived jaw geometry](run1_jaw_geometry.csv) and [comparison plot](jaw_gap_and_midpoint.svg) with the two previous saved-start closures.

Jaw gap and midpoint use the projected inner support planes of the active
URDF finger collision boxes. Positive midpoint shift is toward `finger_1`.
The final pad sample at 1.728 s shows a 49.930 mm gap and +1.962 mm midpoint
shift. The saved-start gaps were 47.258 and 47.344 mm and midpoint shifts
were +0.680 and +0.675 mm at that time. The measured pre-grasp shift is
about 0.50 mm larger than the earlier 1.46 mm cube offset measured at the
interrupted grasp pose.

Error is commanded position minus measured position. The comparison at
0.850 s interpolates between controller samples on each trace's clock.

| Gripper joint | Saved start 1 (rad) | Saved start 2 (rad) | Pre-grasp (rad) | Pre-grasp peak, signed (rad) |
| --- | ---: | ---: | ---: | ---: |
| 1 | −0.01289 | −0.01279 | −0.05292 | −0.30209 |
| 2 | +0.01289 | +0.01279 | +0.01272 | +0.03231 |
| 3 | −0.01262 | −0.01252 | −0.01469 | −0.03161 |
| 4 | +0.01287 | +0.01277 | +0.01269 | +0.03225 |
| Left guide | +0.01288 | +0.01278 | +0.01270 | +0.03228 |
| Right guide | −0.01279 | −0.01269 | −0.05249 | −0.29963 |

All six pre-grasp peak errors were at 1.722 s, the last joint sample.
Joint 1 and the right guide remained at numerical zero throughout the
recorded closure. Their command magnitudes exceeded 0.002 rad by 0.284 s.
Both moved in the saved-start trials. At the nominal open pose, the URDF
gravity moments assist their closure at the saved start and slightly
oppose it at pre-grasp. Joint 2 sees a similar opposing gravity moment
to joint 1 at pre-grasp and still tracked, so the static moments alone
cannot explain the split.
