# GREEN-1 offline plan bundle

This offline tool exports the selected nominal GREEN-1 paths from a saved
stationary workstation capture. It reads ROS CDR files with the existing
ROS 2 types and never creates ROS nodes or sends motion commands.

```bash
source /opt/ros/lyrical/setup.bash
source install/local_setup.bash
study=experiments/cylinder_sorting/2026-12-08_workstation_green_plan_bundle
python3 "$study/bundle.py" build "$saved_capture" "$new_bundle_directory"
python3 "$study/bundle.py" validate "$new_bundle_directory"
python3 "$study/check_saved_bundle.py" "$new_bundle_directory"
```

The export retains the original selected CDR trajectories, their decoded
points and hashes, the private MoveIt planning scene, the expected joint
and object states, the allowed collision matrix and geometry, and the
reference layout. The independent Gazebo pose readback and archived
same-iteration observer joints are recorded separately in
`observed-start.json`. The validator uses the existing 0.002 rad start
and orientation tolerances and 0.1 mm object position tolerance. Passing
the offline test establishes agreement with the recorded assumptions.
Motion admission still requires fresh, independently verified ROS and
Gazebo observations and all existing guards.

The accepted fast candidate is `fast_02`. The first attempt's descent
was rejected. The chosen carry is the only stored carry trial matching
the accepted release's exact recorded duration. The final return is
the retimed replay. See the manifest for excluded trials and the
measurement dependencies of each stage. Pre-close is recorded as a
nominal endpoint specification because this capture contains no
pre-close trajectory file.

The stationary observer measured an arm state approximately zero, while
the planner deliberately built the private start from the saved
nonzero configuration. Consequently the bundle validates against the
saved private scene and the object readback, and rejects the actual
observed start. The offline exercise also verifies rejection after a
0.003 rad joint change and after a 1 mm shift of the target or either
passive cylinder. The archive is suitable for nominal plan review and
for evaluating reuse after measured-state validation.

## Separate entry trajectory

The entry tool plans from the archived, near-zero, same-iteration observer
state to the nominal GREEN-1 bundle start. It keeps the archived gripper
joint positions and uses the detached saved planning scene. The tool
uses private in-process OMPL through the existing plan-only transit
request, then applies the return routine's free-space retiming and
replays the retimed path with collision and joint-limit checks.

```bash
mkdir -p "$entry_log_dir"
ROS_LOG_DIR="$entry_log_dir" ROS_AUTOMATIC_DISCOVERY_RANGE=OFF \
  python3 "$study/entry.py" "$bundle_directory" "$saved_capture" "$new_entry_directory"
```

The output contains a separate CDR trajectory, its decoded points, the
reconstructed URDF/SRDF, and validation evidence. The archive identifies
the profile used to reconstruct the model. It does not contain byte-exact
copies of the original live MoveIt URDF and SRDF parameters. Collision
replay covers every segment at a maximum 5 ms sample period and checks
both endpoint junctions. The report also records analytic velocity and
acceleration extrema. Sampled collision results give no continuous
clearance guarantee. Any future use requires fresh scene and joint
verification and the existing admission and guard checks.
