# Proposals for a later Gazebo experiment

## Finger contacts

Add one SDF contact sensor under each of the existing `finger_1` and
`finger_2` links, scoped to the corresponding
`finger_1_box_collision` and `finger_2_box_collision` shapes. Use the
actual collision names emitted by URDF to SDF conversion.

```xml
<!-- Inside finger_1 in the generated SDF. Mirror for finger_2. -->
<sensor name="finger_1_contacts" type="contact">
  <always_on>true</always_on>
  <update_rate>100</update_rate>
  <topic>/yaw_sweep/finger_1/contacts</topic>
  <contact>
    <collision>finger_1_box_collision</collision>
  </contact>
</sensor>
```

Enable Gazebo's Contact world system if the loaded world lacks it. Subscribe
to each Gazebo Transport `gz.msgs.Contacts` stream, retaining timestamps,
collision pairs, points, normals, penetration depths, and per-contact wrench
fields where the active physics engine supplies them. Check that both finger
streams identify the cube and that their force fields report meaningful
values during loaded contact before treating them as force measurements.
Record through closure, lift, and release. Use the contact points to check
the modeled edge distances.

## Ways to widen the yaw window

- Wider or chamfered pads. Compare a greater usable contact area with the
  clearance required around the support. Match the Gazebo and MoveIt shapes.
- Cube alignment guide. Funnel the cube into a yaw range where the jaws
  meet its sides. Include the guide in collision planning and check the
  fingers can descend and leave freely.
- Gripper roll joint. A joint that rotates the jaw direction about the
  approach axis could add the missing orientation freedom. It would need
  updated kinematics, limits, and collision checks.
