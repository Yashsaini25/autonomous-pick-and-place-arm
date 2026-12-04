# Trial 9 return-validation diagnosis

The historical run and recovery 4 both ended before any return motion.
Trial 9 retains verified simulated physical containment and an ABORTED
protocol outcome. The two historical MoveIt result trajectories and the
risen return start scene were not saved. The seven trajectories and private
scene under `trial_09.candidates/fast_01` are from pickup and carry preview.
They cannot identify the rejecting return waypoint or establish that the
recovery regenerated the same route.

The saved error uniquely identifies
`src/robot_arm_control/robot_arm_control/plan_measured_pick.py:151`,
`replay()`, called by `plan_transit()` at the return-planning call
in `experiments/cylinder_sorting/2026-12-01_batch16/one_cycle.py:908`.
The Boolean expression checks the maximum absolute velocity and acceleration
of each sampled cubic or quintic state against 0.50 rad/s and 1.0 rad/s² in
that planning replay. It raises
`Timed path exceeds checked velocity or acceleration limits` before the
collision callback at the offending sample. The caller reports
`Transit failed validation: Timed path exceeds checked velocity or acceleration limits`.
This establishes a timing-envelope failure, with no collision pair or
contact reported by that check. The historical string alone does not
distinguish the two derivative checks or prove the rest of a rejected
path would have passed.

## Saved and reconstructed states

The saved post-hold arm was approximately
[1.265333, 0.502427, 0.908522, 0.068220, 0.750765] rad.
Its maximum difference from the successful carry endpoint target was
8.5e-12 rad in the saved readback. The gripper was open, with maximum
absolute joint position 0.00005673 rad, and no MoveIt attachments.
The green cylinder was settled in the green bin at
(0.1386550531, 0.0338933649, 0.0360000002) m with quaternion XYZW
(0.0000000961, -0.0000008041, -0.2745192882, 0.9615815932).
Independent Gazebo and MoveIt readbacks agreed. The historical planning start
for the return was the **proposed** raised state, since the retreat itself
had not yet executed. Its original full joint vector was not recorded.

For diagnosis, an isolated MoveIt-only launch with trajectory execution
disabled used the frozen model, the archived pickup private scene's
geometry and allowed collision matrix, the measured post-hold arm and
gripper, and the archived settled cylinder pose. The synthetic follow-state
publisher sent stationary joint feedback only to the isolated domain.
Gazebo remained stopped. The same vertical-IK loop regenerated an
approximately [1.270292, 0.013637, 1.068605, 0.046272, 0.793533] rad
raised arm. The vertical retreat passed 1,101 sampled timing, alignment
and collision checks. The archived ACM is a reconstruction input, rather
than a claim of having captured the live post-drop private return scene.

An initial plan reproduced a valid returned path. In a subsequent fixed
eight-request comparison, four newly generated plans reproduced the same
error, with maximum interpolated acceleration around 1.76948 rad/s².
The others passed the existing planning replay and independently passed
the frozen execution retimer, the measured-to-plan junction and the
unchanged collision replay. Their planned starting positions all matched
the reconstructed raised start. Their command peaks were at most
0.263 rad/s and 0.600 rad/s². One raw accepted plan had a continuous
acceleration peak above the raw sampled threshold between checked samples;
its separately retimed command passed the continuous execution bound.
This comparison does not identify or reproduce either original route.

For reconstructed plan 01, the first violating sample was at normalized
fraction 0.25 of zero-based segment 44, at 4.4000599425 s. This last
segment was 0.00023977 s long. Interpolated arm positions were
[0.1002203730, 0.0594608799, -0.0605530679, 0.0002489315, 0.0011662776] rad.
Joint 1, 3 and 5 accelerations were approximately -1.76251, -1.70088 and
-1.19356 rad/s², while all velocities at that sample were below
0.000063 rad/s in magnitude. The four reproduced failures all occurred
in sub-0.4 ms final segments; no collision caused those rejections.
A short terminal interpolation segment is the strongest explanation
supported by this reconstruction. The exact historical segment and
derivative values remain unknown.

The accepted plans establish a valid approach through the existing
validator and timing policy. The motion implementation remains at
`ffdd5e5`; the evaluation uses a new journal for an operator-authorized
restart at sample 10. Four automatic recoveries are inherited and six are
authorized in total. Recurrent return-envelope rejection stops this
continuation, and no trajectory or guard limits are relaxed.

[Recorded reconstruction results](reconstruction_results.json) ·
[Private scenes, requests and trajectories](reconstruction_evidence.tar.gz)
