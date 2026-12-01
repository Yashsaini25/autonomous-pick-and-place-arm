# Temporary wrapper checks before held-grasp continuation

| Move or stage | Check and threshold |
|---|---|
| All live stages | Available memory ≥1 GiB; controller active and successful; fresh feedback within 1 s; fixed object translation ≤0.1 mm and rotation ≤0.002 rad; sampled state collision-free except the defined finger/cylinder and initial lift/table contact allowances. |
| All arm trajectories | Planned joint 1 stays >1° inside its URDF limits; live joint 1 does likewise; arm tracking error ≤0.02 rad; start agrees with trajectory within 0.002 rad; endpoint error ≤0.002 rad. Free-space moves must hold that endpoint tolerance for 0.5 s within 5 s, with 0.1 s samples. |
| Gripper while arm holds | Arm movement ≤0.02 rad; gripper non-closure tracking error ≤0.02 rad; controller goal accepted and successful. |
| Pregrasp transit | Gripper pre-close 0.025 rad; free-space speed/acceleration scaling 0.30/0.60; pickup cylinder movement ≤0.1 mm before closure; exact path rechecked. |
| Descent | Saved speed; pickup joint 2 ≤42°; planned IK and collision checks, 0.15 mm position and 0.2 mm lateral tolerances; arm endpoint ≤0.002 rad. |
| Closure on cylinder | Before the 23 mm gap or detected cylinder movement, gripper tracking ≤0.06 rad; afterward ≤0.02 rad. Controller must report success. Final jaw gap 19.5–20.6 mm, varying ≤0.05 mm over 0.5 s; cylinder XY displacement <0.5 mm from pregrasp; each final joint error ≤0.01 rad. All joint errors are recorded. **No 0.002 rad closure endpoint check.** |
| 5 mm lift | Saved speed; joint 2 ≤42°; 0.15 mm IK, 0.2 mm lateral and table-contact allowance checks; arm endpoint ≤0.002 rad. Measured cylinder rise <4 mm triggers reopen, staged return and reset; >6 mm is an anomaly. |
| Extra 20 mm lift | Saved speed; same arm/IK and clearance checks; total measured rise 23–27 mm; arm endpoint ≤0.002 rad. |
| Carry | Attached-cylinder collision checks and revalidated constant-height path; free-space scaling 0.30/0.60; arm endpoint ≤0.002 rad for 0.5 s within 5 s. Live cylinder center is compared with the FK attachment estimate; >4 mm separation stops the carry as a possible dropped cylinder. At release its center must be ≤10 mm from bin center, bottom ≥5 mm above rim, and drop ≤40 mm. |
| Release/opening | Gripper opening endpoint ≤0.002 rad; arm held within 0.02 rad. Settled cylinder must be contained in the correct bin and rest on its floor (floor tolerance 1 mm; footprint tolerance 0.1 mm). |
| Retreat | Open-gripper collision and vertical checks; 40 mm rise with 0.2 mm lateral and 0.15 mm IK tolerance; arm endpoint ≤0.002 rad. |
| OMPL return | Open-gripper collision validation; free-space scaling 0.30/0.60; endpoint ≤0.002 rad for 0.5 s within 5 s; final saved-start error ≤0.002 rad. |
| Reset | Next sampled pose collision-free at saved start; stable target Gazebo readback and MoveIt sync within 0.1 mm; for an unconfirmed set_pose poll every 0.5 s up to 20 s, logging reply latency and match delay. |
| Pre-motion scene | All configured object poses verified within 0.1 mm; no attached object; all three controllers active; held pose checked against previous readback and recorded closure result. |
| Private pickup preview | Grasp IK residual ≤0.15 mm, jaw-axis alignment ≤1°; pickup joint 2 cap 42° (solver uses a 0.04° margin); balanced pad first gaps ≤0.12 mm and closed penetration between 0.02 and 0.25 mm; descent lateral error ≤0.2 mm. Closure preview rejects penetration below −1 mm or unbalanced contact above 0.2 mm. |
| Private lifts/carry | Lift waypoint IK residual ≤0.15 mm, axis ≤2°, joint step ≤0.04 rad, lateral error ≤0.2 mm; initial table penetration ≥−0.15 mm and later clearance ≥2.5 mm. Carry checks IK ≤0.15 mm, axis dot ≥0.99985, waypoint joint step ≤0.12 rad, endpoint branch difference ≤0.015 rad, height deviation ≤0.25 mm, and endpoint axis ≤1°. |
| Feedback and execution | Expected joint names and finite feedback; action server available within 4 s, goal acknowledgement within 5 s; feedback no older than 1 s; action deadline max(30 s, 12× trajectory duration); successful action status and error code 0. For gripper phases arm drift ≤0.02 rad. Fixtures require fresh pose feedback and ≤0.1 mm / 0.002 rad movement. |
| Failed-first-lift recovery | Rise below 4 mm triggers reopen, 40 mm staged return and next-pose reset. Rise above 6 mm is an anomaly. Reopening is collision-checked and subject to the opening criteria; return and reset use their normal checks. |

The inherited 0.002 rad **closure endpoint** check was a free-space tolerance
applied to contact. It was replaced by the closure row above. The 0.002 rad
trajectory-start check remains for closure because it checks the pre-close
configuration *before* contact, ensuring the exact checked path starts from
the observed joints. Arm endpoint checks remain on lifts and retreat because
the instruction applies the tolerance to arm moves. Gripper opening keeps
the 0.002 rad endpoint requirement.

The 0.02 rad gripper feedback limit after the monitor switch applies during
closure, not as its final contact-position tolerance; the explicit contact
endpoint is 0.01 rad per joint. Cylinder release intentionally changes pose;
fixed objects remain subject to the 0.1 mm monitor. First-lift <4 mm uses
the approved recovery path; a measured rise of 4–6 mm is considered a
passed first lift. During closure the switch may occur earlier than 23 mm
if observed cylinder displacement reaches 0.001 mm, preserving the existing
monitor's earlier-contact safeguard. Model collision checks use permitted
finger/cylinder contact and an initial-lift table-contact allowance; other
reported collision contacts are rejected.

The inherited wrapper only checked the cylinder's carry position at the
end of the move. The temporary copy now also stops when its live center is
over 4 mm from the FK attachment estimate. This conservative check can stop
on delayed or misaligned feedback; it does not relax any tracking tolerance.
