# Batch 6 stop record

`reconcile.json` records the confirmed cylinder reset and independent Gazebo
and MoveIt readbacks. `joint1_margins.json` records the three seeded release
paths and 60 pickup grid points. These are private sampled previews, not a
bound on all continuous pickup locations or all future plans.

`unconfirmed_replies.jsonl` records the green +10 mm drop request, whose
first independent readback was 192.686 mm from the target. The approved
0.1 mm rule stopped the test. A later read-only status found the cylinder
at the requested XY in the green bin, indicating delayed application; the
reply output does not distinguish a timeout from a negative response.
MoveIt retained the cylinder's pick pose. No arm motion followed and no
new drop is counted. The cylinder scene needs reconciliation before motion.

`memory-joint1.csv` logs available memory during the private sweep;
`memory-drop.csv` covers the attempted drop. `drop_results.json` records
that no test completed and the pick pose was not restored. The temporary
cycle wrapper was prepared but did not run.
