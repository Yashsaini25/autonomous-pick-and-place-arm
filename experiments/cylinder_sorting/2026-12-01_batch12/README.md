# Batch 12 held-grasp continuation

The user changed the 0.1 mm movement check to apply to fixed fixtures;
held-cylinder drift before the first lift is limited to 0.5 mm in XY from
the closure-end pose. `held_gate_dry.json` records independent readback,
closure verification, and a private first-lift replay. The held-XY guard,
closure, carry monitor, and settling boundary checks were also exercised
without commands.

`resumed_cycle.json` records the live continuation. Closure gap was
19.905609 mm, stable for 0.702 s; its largest absolute gripper target error
was 0.002245 rad. XY drift from closure end was 0.479915 mm at that check
and 0.480785 mm on the fresh readback immediately before the first lift.
Measured rise was 4.996653 mm after the first lift and 24.982757 mm total.
The fixed-fixture monitor did not trip.

The private carry preview passed. The wrapper stopped before sending a
carry goal because its arm-feedback timestamp was older than 1 s when the
attachment guard ran. Blocking private planning could delay callback
servicing, but the captured data does not establish the cause. Later status
found the controllers active and the cylinder still at carry height in
Gazebo. The shared MoveIt world retained the original pick-pose cylinder,
with no attached object; attachment was private to planning. Keep the scene
still. No release, return, reset, or sorting batch followed.
