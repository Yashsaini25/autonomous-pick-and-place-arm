# Open-bin cylinder drop study

The bins have a 70 × 70 mm outer footprint, 5 mm walls, a 60 × 60 mm
opening, a 40 mm rim, and a 26 mm floor. The modeled upright carry
puts the cylinder bottom at about 65 mm, so the vertical gap to the
floor is about 39 mm. Each bin has one floor collision and four wall
collisions. The collision surfaces copy the cylinder SDF's friction,
bounce, and contact elements. The pick table retains the Batch 2
dimensions, position, and 85° yaw.

[Red SDF](models/sorting_bin_red.sdf) · [Green SDF](models/sorting_bin_green.sdf) · [Blue SDF](models/sorting_bin_blue.sdf)

The private preview starts with the cylinder attached after the
revalidated 155 mm, 65° pickup and its two lifts. It tests the
506-point destination grid from Batch 2. It tries a centered release
and selected offsets inside the 10 mm disk while keeping the cylinder
center at carry height. It also tries the lift's natural inclination,
upright, and selected inclinations up to 30°. Every passing row has a
sampled collision check of the timed carry and in-place opening
against the table, bin, robot and attached cylinder. The cylinder
bottom must finish between 5 mm above the rim and 40 mm above the
floor. The 42° joint 2 pickup cap still applies to the pickup.
The map identifies release solutions above that cap separately.

The CSV uses world coordinates in metres and reports clearance and
residual in millimetres. Footprint-overlap rows record centered IK
diagnostics and exit before carry checks. Saved-arm clearance is a
lower bound calculated from the rounded enclosing box, independent
of the smaller solid volume of the open bin.

[Drop map CSV](drop_map.csv) · [Heatmap](drop_map.png) · [Summary](drop_summary.json)

Three bins are geometrically impossible on this grid at any yaw.
Each bin contains a 35 mm-radius disk, so qualifying centers must
be at least 50 mm from the table and 85 mm from one another. There
are 67 possible centers and 287 pairs even under these relaxed
conditions, with zero triangles. Actual bin footprints are checked
as rotated squares, with the 15 mm gap measured between their
edges. The layout search tested yaw angles at 5° intervals.

[Private layout verification](layout_verification.json)

## Batch 3 result and live-run stop

The final drop map contains all 506 grid points: 404 bin-footprint/table
overlaps and 102 full private carry-and-opening previews. Of all tested
release IK solutions, 388 passed the position and axis tolerances. No
point was blocked solely by the 42° pickup cap. The sampled joint 2
values, residuals, release geometry and collision clearances are in the
CSV. The heatmap distinguishes the fixture overlaps, full previews and
layout-eligible sites. The minimum reported collision clearance is
effectively zero at the permitted pad-to-cylinder grasp contact; no
disallowed contact was accepted.

The 39 full-preview sites with at least 15 mm table gap and a certified
40 mm saved-arm lower bound had no compatible pair at the map's default
bin yaw. The separately checked rotated layout selects two bins. Red is
at (140.059, 37.529) mm and green at (172.022, 120.451) mm, both at
−10° yaw. Their edge gap is 17.213 mm; their table gaps are 18.041 and
24.095 mm, and their saved-arm lower bounds are 40.703 and 100.469 mm.
The relaxed disk bound proves that three 70 mm bins cannot fit on this
grid with the required gaps, even before applying arm and collision
constraints.

The proposed 26 mm floor gives modeled release-to-floor drops of 37.684
mm for red and 36.184 mm for green. These are private kinematic and
collision results. They do not establish live drop retention, wall
bounce, controller tracking or a completed pick-and-place cycle.

The approved live restore call printed in-call Gazebo and MoveIt
readbacks for the pick table, two bins and the first red cylinder pose,
and MoveIt reported the saved start collision-free. It then stopped on
the restore script's no-motion joint/controller drift guard. A later
read-only status check instead found the original cube scene, with all
three controllers active and the arm 0.099930 rad from saved start. This
contradictory scene readback was treated as unresolved. No cylinder
drop trials or arm cycle were run. The status-reported cube poses and
current gripper readings are recorded in `PROJECT_STATUS.md`.
