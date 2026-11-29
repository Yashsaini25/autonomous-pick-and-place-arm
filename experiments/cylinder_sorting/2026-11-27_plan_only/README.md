# Cylinder sorting plan-only preview

The experiment defines an upright 20 mm diameter, 20 mm high cylinder.
[The Gazebo model](sorting_cylinder.sdf) is derived from the archived cube
SDF. It retains the 20 g mass, gravity and surface XML. The cylinder's
principal inertias are 1.166666666666667 × 10⁻⁶ kg·m² about each horizontal
axis and 1.000000000000000 × 10⁻⁶ kg·m² about the vertical axis. The empty
friction, bounce and contact elements inherit simulator defaults.

[The table check](table_preflight.json) uses 1,861 samples of the saved
start and transit. The private table is 168.924 by 353.208 by 40 mm,
rotated 67.5° and centered at world XY (51.792, 125.036) mm. Its top is
40 mm above world Z zero. The bounding box includes the entire circular
footprint at every sampled center. The collision check passed on the
full box and up to 16× its horizontal size at the same height. This
sweep did not establish a finite larger-size limit. The taller private
positive control registered collisions. These tests address robot–table
collision along the saved trajectory.

## Pickup model

The listed yaw is the requested jaw axis from the 17 candidates around
azimuth minus 65°. The IK accepts at most 0.15 mm position residual and
1° jaw-axis error. A diagnostic retry at the URDF limit identifies IK
failures caused by the 41.96° pickup cap.

For contact balance, the robot's URDF pad boxes are clipped to the
cylinder's 20 mm height. The floor projection of each clipped pad is
expanded by a disk with a 10 mm radius. Intersecting those polygons
with the jaw line locates the two center positions at first contact.
The aperture is solved where those boundaries meet, and the tool is
offset so their midpoint coincides with the cylinder center.
The timed closure adds a modeled 0.10 mm overlap at each pad. The CSV
reports first-contact gaps, commanded-closure gaps and the signed
midpoint offset toward finger 1. The pilot at 155 mm and 65° passed
with a 0.0056 mm midpoint offset and pad gaps within 0.000011 mm of
zero at first contact. Applying the proposed 1.5 mm offset to the same
pad geometry gives one 1.49 mm overlap and one 1.49 mm gap at that
aperture. [Pilot contact geometry](contact_pilot.json)

Each full pickup preview checks a coordinated 0.025 rad pre-close,
OMPL transit, 40 mm vertical descent, 4 s closure, 5 mm initial lift
and 20 mm extra lift. The MoveGroup action is plan-only and carries
a private world diff. Clearance columns give the full-scene MoveIt
minimum where available, plus the modeled cylinder/table gap on
each lift. Fixed near-contacts can dominate the full-scene minimum.
The clearance and contact estimates describe collision geometry.

## Maps and fixtures

- [Pickup CSV](pick_map.csv) and [pickup PNG](pick_map.png)
- [Placement CSV](place_map.csv) and [placement PNG](place_map.png)
- [Sweep summary](sweep_summary.json)

All placement targets put the 60 × 60 × 40 mm destination block
through the retained pick table. This includes the old destination
center (135, 70) mm. The placement CSV records the fixture collision
at each of the 506 targets. The placement stages and their IK and
clearance fields are unavailable for this layout. A placement map
for a smaller table or a disjoint destination area requires those
fixture choices and a new private preview.

With the ROS and workspace setup sourced, the experiment can be checked
with these commands from the repository root. The sweep resumes from its
per-point JSONL checkpoint. The report rebuilds the CSV and PNG exports.

```bash
python3 experiments/cylinder_sorting/2026-11-27_plan_only/table_preflight.py
python3 experiments/cylinder_sorting/2026-11-27_plan_only/run_sweep.py --pilot
python3 experiments/cylinder_sorting/2026-11-27_plan_only/run_sweep.py --workers 4
python3 experiments/cylinder_sorting/2026-11-27_plan_only/report_maps.py
```

The pick arc's margin is measured against failed **sampled points**.
Continuous placement errors, gripper slip, controller tracking and
contact performance are unmeasured. A physical pickup table and
basket walls require their own collision and support checks.

## Results and proposed sampling

Of 506 pickup poses, 349 passed grasp IK and 106 passed the complete
preview. The failures were 156 reach or yaw-criteria failures, one
pickup-cap failure, 229 descent failures and 14 initial-lift failures.
At 100 mm and 20°, the residual under the 41.96° cap was 0.1516 mm.
The same numerical test at the URDF limit achieved 0.00000015 mm
residual at joint 2 = 43.024°. The configured pickup cap was retained.

The largest sampled arc band with the required margin spans 140–155 mm
radius and 50–120° azimuth. Its area is 2,703.1 mm². All 60 tested points
in the band passed and the nearest failed grid sample was 5 mm away.
The old destination is only 58.42 mm from this band in addition to
intersecting the table.

Proposed sampling uses a persistent random generator with seed
`20261129`. Draw `u` uniformly from `[140², 155²]` and take `sqrt(u)`
as the radius in mm. Draw azimuth uniformly over 50–120° and convert
to world XY. Use z = 50 mm, upright orientation, and draw one of red,
green and blue with equal probability. Once three basket sites pass
the collision and spacing checks, assign red, green and blue in order
of increasing azimuth. The retained full-grid table has no eligible
basket coordinates for that mapping.
