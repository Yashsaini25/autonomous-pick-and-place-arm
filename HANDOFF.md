# Handoff

Batch 18E continuation is complete. The Gazebo simulator stopped after the
1.5 rad/s blue preparation timeout. Host readback found the blue cylinder in
Gazebo only, with the arm at saved start and no attachment. The unfinished
identity and all historical latches remain preserved. Check actual host
processes and live state before startup. Use the documented explicit
prior-stopped-guard IDs for any authorized fresh calibrated session.

Batch 19 is frozen at the 1.0 rad/s model with gain 0.2, 100 Hz controller,
1 ms physics, 0.30 rad/s and 0.60 rad/s² free-space commands, quarter lifts,
0.75 descent scale, measured carry revalidation, boolean collision checks
and fresh reset readback. Green/red/blue passed in 149.97/146.03/163.62 s
with 0.012364 rad peak arm tracking. The 218.88 s reference profile remains
the rollback. The 1.5 rad/s profile reached 0.468 rad/s on a qualified red
path but its green and red cycles were longer. The later blue preparation
stopped before motion. No higher stage ran.

Review the [continuation report](experiments/cylinder_sorting/2026-12-04_batch18e_continuation/REPORT.md)
and [Batch 19 plan](experiments/cylinder_sorting/2026-12-04_batch18e_continuation/BATCH19.md)
before launching the 20-trial schedule. Zero evaluation trials ran. Batch 16
remains closed with sample 20 unattempted. Single-servo gripper dynamics,
physical joint-limit calibration and vision remain deferred. Historical
fdf481a is on origin/main. The continuation is local pending push approval.
