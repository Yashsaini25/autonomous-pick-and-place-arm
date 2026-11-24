# First saved pick with the 23 mm gripper monitor

The temporary wrapper used the original saved pick and reset routines.
It established the coordinated 0.025 rad pre-close at the saved
start, then validated and executed the saved transit and descent
with the measured aperture held. The closure retained its saved
four-second profile and target. The 0.06 rad stop was active until the
projected pad gap reached 23 mm or the cube pose changed. A displacement
of 1 µm or a rotation of 0.005° was sufficient to mark cube motion in
Gazebo. The original controller, collision geometry, lift checks, and
reset tolerances stayed in use.

Controller and Gazebo pose data use native simulation timestamps.
The merged trace retains both the original arm and Gazebo timestamps
for each gripper sample. Pad geometry is projected along the jaw axis at
closure start. The start of detectable cube motion is a proxy for
contact because the live world exposes no finger-contact stream.
The accompanying metrics also record when the modeled finger and cube
boxes first overlap in the recorded poses.

- [Synchronized controller and pad/cube trace](synchronized_trace.csv)
- [Closure and lift plot](pick_cycle.svg)
- [Per-joint peaks and cube pose deltas](closure_and_lift_metrics.json)
- [Action results and independent Gazebo readbacks](batch.json)

The 23 mm gate switched at a sampled gap of 22.960 mm with no detectable
cube motion at 3.198 s from the first measurable closure command.
Tracking error first exceeded 0.005 rad at 0.470 s on joint 1. The gap
was 54.600 mm, and the cube remained seated and stationary. This
0.005 rad threshold is for reporting the onset of tracking lag.
The first detectable cube motion came at 3.719 s, at a 20.056 mm gap
and 1.685 mm midpoint shift. The sampled model also first showed pad
and cube box overlap at that time, on `finger_1`.

| Joint | Peak error before first cube movement (rad) | Peak error from first movement through extra lift (rad) |
| --- | ---: | ---: |
| 1 | −0.034519 | −0.003199 |
| 2 | +0.034519 | +0.003199 |
| 3 | −0.033776 | −0.003130 |
| 4 | +0.034457 | +0.003193 |
| Left guide | +0.034491 | +0.003196 |
| Right guide | −0.034239 | −0.003173 |

All six pre-contact peaks occurred at 2.091 s, and all six post-contact
peaks occurred at 3.720 s. The 0.06 rad monitor would have remained
below its abort threshold throughout this measured load case.

Gazebo verified 5.021 mm of cube rise on the first lift and 25.013 mm
total. The yaw was −1.545° after the extra lift, a +0.955° change from
the initial pose. After the saved reset, the cube was at
`(0.070550803, 0.140963037, 0.049999988)` m with −2.689° yaw. This is
0.09844 mm from the saved center and −0.189° from the pre-pick yaw.
Both supports retained their poses. The arm finished within
0.001157 rad of the saved start and the read-only start check passed.
Peak arm tracking error for the whole sequence was 0.009208 rad.

The merged trace contains 3,311 samples with a median gripper period
of 10 ms in simulation. Maximum nearest-sample skew was 3 ms for arm
feedback and 9 ms for Gazebo poses.
