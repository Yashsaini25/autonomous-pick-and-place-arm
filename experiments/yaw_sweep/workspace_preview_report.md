# Preview of jaw yaw and approach tilt

Yaw is in world coordinates. Approach tilt is the angle of the 40 mm vertical-span approach line from vertical. The tool jaw target stays horizontal. A tilted path is not a command to tilt the gripper.

The bounded search uses a 5° jaw-heading grid over 360°, with 0.5° refinement within 5° of accepted coarse IK. Tilted paths sample twelve azimuths at 30° intervals. The table range uses sampled clear open approaches from a centered grasp, before closing. It gives extrema, not a guarantee that every angle between them passes. A passing grasp additionally meets both 1.6° pad limits and both 4 mm edge distances at the commanded closure, and passes the timed approach, closure, both modeled lifts, and MoveIt plan-only transit. It does not establish contact force or a physically verified pick.

## A. Saved position

| Cube yaw | 0° tilt jaw yaw | 10° tilt jaw yaw | 20° tilt jaw yaw | 30° tilt jaw yaw | Passing tilts |
|---:|---|---|---|---|---|
| -45° | -3.00 to -1.52 | -4.00 to -1.52 | -4.00 to -1.52 | — | — |
| -40° | -3.00 to -1.52 | -4.00 to -1.52 | -4.00 to -1.52 | — | — |
| -35° | -3.00 to -1.52 | -4.00 to -1.52 | -4.00 to -1.52 | — | — |
| -30° | -3.00 to -1.52 | -4.00 to -1.52 | -4.00 to -1.52 | — | — |
| -25° | -3.00 to -1.52 | -4.00 to -1.52 | -4.00 to -1.52 | — | — |
| -20° | -3.00 to -1.52 | -4.00 to -1.52 | -4.00 to -1.52 | — | — |
| -15° | -3.00 to -1.52 | -4.00 to -1.52 | -4.00 to -1.52 | — | — |
| -10° | -3.00 to -1.52 | -4.00 to -1.52 | -4.00 to -1.52 | — | — |
| -5° | -3.00 to -1.52 | -4.00 to -1.52 | -4.00 to -1.52 | — | — |
| +0° | -3.00 to -1.52 | -4.00 to -1.52 | -4.00 to -1.52 | — | — |
| +5° | -3.00 to -1.52 | -4.00 to -1.52 | -4.00 to -1.52 | — | — |
| +10° | -3.00 to -1.52 | -4.00 to -1.52 | -4.00 to -1.52 | — | — |
| +15° | -3.00 to -1.52 | -4.00 to -1.52 | -4.00 to -1.52 | — | — |
| +20° | -3.00 to -1.52 | -4.00 to -1.52 | -4.00 to -1.52 | — | — |
| +25° | -3.00 to -1.52 | -4.00 to -1.52 | -4.00 to -1.52 | — | — |
| +30° | -3.00 to -1.52 | -4.00 to -1.52 | -4.00 to -1.52 | — | — |
| +35° | -3.00 to -1.52 | -4.00 to -1.52 | -4.00 to -1.52 | — | — |
| +40° | -3.00 to -1.52 | -4.00 to -1.52 | -4.00 to -1.52 | — | — |
| +45° | -3.00 to -1.52 | -4.00 to -1.52 | -4.00 to -1.52 | — | — |

| Tilt | Yaws with full pass | Yaws with open approach | Support buffer on passing approaches |
|---:|---|---:|---:|
| 0° | None | 19/19 | — |
| 10° | None | 19/19 | — |
| 20° | None | 19/19 | — |
| 30° | None | 0/19 | — |

The support buffer is the largest tested per-face expansion that remained clear along the chosen approach. The discrete buffers are 0.5, 1, 2, 4, and 8 mm. A 0 mm entry means the unexpanded support cleared the sampled path and the first expansion did not. It measures clearance to the support, not grasp quality.

### Reference checks between the 5° samples

| Cube yaw | Jaw target | Tilt | IK directions | Clear directions | Best support buffer (mm) | Full pass |
|---:|---:|---:|---:|---:|---:|---|
| -4° | -2.5° | 0° | 1/1 | 1/1 | 8.0 | yes |
| -4° | -2.5° | 10° | 8/12 | 3/12 | 8.0 | yes |
| -4° | -2.5° | 20° | 6/12 | 1/12 | 8.0 | yes |
| -4° | -2.5° | 30° | 6/12 | 0/12 | — | no |
| -2.5° | -2.5° | 0° | 1/1 | 1/1 | 8.0 | yes |
| -2.5° | -2.5° | 10° | 8/12 | 3/12 | 8.0 | yes |
| -2.5° | -2.5° | 20° | 6/12 | 1/12 | 8.0 | yes |
| -2.5° | -2.5° | 30° | 6/12 | 0/12 | — | no |
| -2° | -2° | 0° | 1/1 | 1/1 | 8.0 | yes |
| -2° | -2° | 10° | 7/12 | 3/12 | 8.0 | yes |
| -2° | -2° | 20° | 6/12 | 1/12 | 8.0 | yes |
| -2° | -2° | 30° | 6/12 | 0/12 | — | no |

## B. Workspace grid, vertical approach

Radii are 125, 155 and 185 mm. World azimuths are 56°, 67° and 78°. Radial spacing is 30 mm and azimuthal spacing is about 24–35 mm along the corresponding arc. Each private scene uses one pickup support at the tested XY position with the same height and size as the saved support.

| Site | World XY (m) | Sampled yaw range across open approaches | Cube yaws with full pass |
|---|---|---|---|
| R1A1 | (0.0699, 0.1036) | None sampled | None |
| R1A2 | (0.0488, 0.1151) | None sampled | None |
| R1A3 | (0.0260, 0.1223) | None sampled | None |
| R2A1 | (0.0867, 0.1285) | -10.00° to -8.01° | -10° |
| R2A2 | (0.0606, 0.1427) | +1.00° to +2.99° | +0° |
| R2A3 | (0.0322, 0.1516) | +12.00° to +13.99° | None |
| R3A1 | (0.1035, 0.1534) | None sampled | None |
| R3A2 | (0.0723, 0.1703) | None sampled | None |
| R3A3 | (0.0385, 0.1810) | None sampled | None |

See [row-level data](workspace_preview.csv) for the yaw range at every site and cube yaw.
An empty result is a rejection in this sampled search. It does not establish that a site or yaw is unreachable.
The [position-only diagnostic](workspace_position_reach.log) reached all nine cube centers within 0.03 mm. At 125 mm the horizontal-jaw contact IK existed, but no sampled descent passed. At 185 mm there was no sampled horizontal-jaw contact solution under the grasp solver limits. Neither result is a blanket workspace limit.

Between-grid check at R2A3, cube yaw 11°: full preview yes, open approach yaw +12.00 to +13.99.