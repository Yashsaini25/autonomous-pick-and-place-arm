# Alignment region around the saved pick center

The 13 by 7 grid uses radial and across offsets from the saved center
`(0.0704613924, 0.1410042092)` m. Positive radial points away from the
base and positive across rotates that direction 90° counterclockwise.
The three yaws are −2.5°, −1.56° and −4.0°. The 25 mm support stays at its
saved position in every preview. The 20 mm cube center is at 50 mm
height. For full pickup previews the planner uses the saved initial
joints, the measured pickup's existing 41.96° solver cap and tolerances,
and the 0.025 rad coordinated pre-close with its existing validation.
OMPL transit requests use the previously verified 0.30 velocity and
0.60 acceleration scalings.

All 101 poses inside the pickup support's footprint passed the full
preview. The saved center gives the largest rectangle at each yaw and
across their intersection. Its offsets span −1.5 to +1.5 mm radially and
−1 to +1 mm across. Requiring the geometry API to pass as well leaves
20 common points. The best center for this stricter set is 1 mm inward
with no across shift, giving a centered rectangle of ±0.5 mm radially
and ±1 mm across. Both results use the current fixed support.

- [Grid CSV](grid.csv) gives aligned IK, yaw, maximum pad angle, minimum
  pad contact centroid distance from a cube edge, support margin and
  preview status for each point. The `selected_` columns come from the
  passing full preview. The `best_geometry_` columns describe the
  highest-ranked balanced geometry even if no complete route passed.
  Relative yaw is cube yaw minus jaw yaw modulo 180°.
- [Pass-region map](passing_region.svg) and
  [rectangle summaries](region_summary.json) use full-preview passes.
  Each rectangle is centered on a sampled point and includes only
  tested pass cells. Largest area is ranked first for the rectangle,
  and the lesser half-width is ranked first for symmetric margin.
  The all-yaw result uses the intersection of the three yaw masks.
  Grid results describe sampled poses. Collision checks do not certify
  intermediate poses, future randomized transit routes, or lift
  success under contact dynamics.
- [Geometry API](grasp_query.py), [replay tests](test_grasp_query.py)
  and [replay comparisons](replay_outcomes.json) use the same IK
  generator, balanced contact criterion and pad metrics as the pickup.
  World XY is in metres and cube yaw is in degrees. The query returns
  the modeled jaw yaw modulo 360° in the atan2 convention, or `None`
  if all candidates fail the balanced contact search. `graspable`
  returns `(passed, reason)` and requires aligned IK and at most 1.6°
  maximum pad angle. It is a geometry screen. Full transit, support
  footprint, reopening and physical contact are checked elsewhere.
- [Replay mismatches](replay_mismatches.csv) list every difference against
  the archived outcomes. [Grid screen disagreements](grid_screen_disagreements.csv)
  compare the same screen against the full planning result at every new
  point. In the historical replay, three scheduled cases have no measured
  result. The interrupted return in case 5 has a recorded failed first lift.

After sourcing the project's ROS 2 and workspace setup, run the
replay with

```bash
OPENBLAS_NUM_THREADS=1 python3 experiments/yaw_sweep/2026-11-27_alignment_region/test_grasp_query.py --report
```

With the existing scene and MoveIt running, `run_grid.py` writes
missing points to the raw JSONL records. It submits plan-only requests
and collision-checks private snapshots. `report_grid.py` regenerates
the CSV, map and rectangle summaries from those records.
