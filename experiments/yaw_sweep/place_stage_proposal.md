# Fixed destination place stage — proposal

## Destination

Use a **35 × 35 × 40 mm** upright box support centered at
**(0.135, 0.070, 0.020) m** in world coordinates. Its top is at 0.040 m.
The destination center is **95.95 mm** horizontally from the saved pick
support. A flat, centered 20 mm cube would have center (0.135, 0.070, 0.050) m.
For a cube at −36° yaw, its nominal projection leaves approximately 3.53 mm
of margin on each support axis before position error.

An offline MoveIt collision check found a clear 40 mm open-gripper vertical
approach to tool XYZ (0.135, 0.070, 0.0505) m at a −36° horizontal jaw-axis
target. The original pick support was present in this private scene. The
destination support still cleared the sampled open approach when expanded by
8 mm per face. The endpoint joints in radians were approximately
(0.915756, 0.717849, 0.820874, 0.314464, 0.692652). This establishes one
modeled reachable open pose and approach, not a validated carrying route.
The actual release tool goal must be derived from the measured hold.

## Stage sequence

1. After a verified pickup and initial 5 mm rise, finish the lift and
   remeasure the held cube and tool. Compute the rigid cube-to-tool
   relationship from that observation. Build a private collision scene
   with both supports and a held cube using only intentional finger contact
   allowances. Include the ground and all required robot geometry.
2. Generate candidate cube headings acceptable at the destination. For
   each cube pose, compute the tool pose from the measured attachment
   transform. Plan to a pre-place pose above the destination with MoveIt,
   including the held cube in the collision path. Recheck the path at
   the actual start, including the route away from the pickup fixture.
3. Lower in stages. For measured cube center height z and rotation R,
   current bottom height for a 20 mm cube is
   `z_bottom = z - 0.010*(abs(R[2,0])+abs(R[2,1])+abs(R[2,2]))`.
   A 0.5 mm trial release gap targets `z_bottom = 0.0405 m`.
   Recompute clearance at each sample because the orientation can change
   during IK. Remeasure at the inspection height and replan the short final
   descent if the cube-to-tool transform has changed.
4. Verify a stable hold, sufficient support footprint margin, a release
   gap near target, and a collision-checked opening path. Stop on slip,
   an unexpected cube pose, a controller error, or inadmissible contact.
   With the arm stationary, open using the existing gripper controller
   only after the release geometry passes.
5. Confirm repeated stationary Gazebo observations after opening.
   Check that the cube is seated and inside the destination footprint,
   that it is no longer following the gripper, and that the fingers
   reached the open target. Where no motion is needed to establish
   separation, use the stable settled pose and full-open clearance.
   Once seating is verified, use that measured world pose for the
   upward retreat and checked return to ready. Updating the shared
   planning scene requires approval.

## Five-repeat verification

For each authorized repeat, save the planned destination cube pose,
measured source pose, cube-to-tool transform before transfer,
commanded and actual release gap, measured touchdown and final
settled poses, and controller and planner results. Log signed X/Y/Z
errors in mm, horizontal error norm in mm, yaw error in degrees
(wrap by 90° for square footprint equivalence), full orientation
error if relevant, minimum support margin, settling time and outcome.
Use the settled cube pose minus the planned cube pose, not the tool
pose, to calculate placement error.

Report all five rows including failed attempts. Summarize mean and
maximum horizontal error, signed XY bias, and mean and maximum absolute
yaw error across successful placements. A proposed trial pass is:
verified hold through transfer, seated cube with at least 1 mm footprint
margin, XY error at most 2 mm, and a completed return to ready. Verify
the achievable yaw tolerance before making it a pass/fail condition.

Adding the destination in Gazebo or the shared MoveIt scene, changing
files outside the approved experiment scope, and running any motion
require explicit approval.
