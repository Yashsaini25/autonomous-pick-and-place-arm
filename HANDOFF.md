# Handoff

Batch 18E is closed and qualified. The 230a1bd commit is verified on origin/main.
Batch 19 retained the frozen 1.0 rad/s model, gain 0.2, 100 Hz controller,
1 ms physics, 0.30 rad/s free-space speed and 0.60 rad/s² acceleration.
The 218.88-second configuration and other rollback profiles remain available.

Batch 19 stopped after nine attempts. Five complete protocols, seven verified
physical sorts, four aborted attempts and two unknown physical outcomes are
recorded. Trials 10–20 retain their exact original positions and remain
unattempted. Recovery 4 rejected the same return timing before motion, after
trial 9 had physically sorted into the green bin. The four authorized
recoveries are exhausted. Do not restart this evaluation without new recovery
authorization and a validated return path.

After twelve private plan-only checks, the held simulator was verified at
the same release pose with the cylinder settled and both scenes synchronized.
It was then stopped, with no Gazebo or MoveIt processes remaining. The
latest controlled-stop guard session is 20261204T173843Z-108575. Preserve its
latch alongside session 20261204T173158Z-107378 from recovery 1.
Review the [Batch 19 report](experiments/cylinder_sorting/2026-12-04_batch19/REPORT.md)
and [presentation evidence](experiments/cylinder_sorting/2026-12-04_batch19/presentation/README.md).
Batch 19 changes remain local pending push approval.
