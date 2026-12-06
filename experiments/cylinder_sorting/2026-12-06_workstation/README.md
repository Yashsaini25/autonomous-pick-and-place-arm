# Integrated robotic sorting workstation

This Gazebo-only configuration shares the qualified arm, controls and
guarded motion code with the earlier demonstrations. The historical Batch 19
campaign and single-object demonstration retain their existing entry points.
Commit `bdcb02b` contains the qualified narrow-platform three-object rollback
and its evidence.

The integrated station is unqualified. Freshness gaps in the stationary
monitoring tests kept the sorting gate closed. The separately selectable
same-iteration observer is experimental. [Simulator progression and clock audit](PROGRESSION.md) · [Same-iteration monitoring](SYNCHRONIZED_STATE.md) · [Earlier protected stops](FEEDBACK_PIPELINE.md)

## Fixture geometry

All dimensions are in millimetres in the unchanged world frame. +X is to
the right and +Y is up in the overhead view.

| Component | Dimensions | World XYZ at geometric centre |
| --- | --- | --- |
| Baseboard | 430 × 400 × 8 | (−5, 50, 4) |
| Mounting pedestal | 128 × 128 × 41.5 | (0, 0, 28.75) |
| Pickup platform | 200 × 90 × 32 | (10, 141, 24) |
| Red tray | 96 × 58, rim at Z 40 | (−155.255, 49.593, —) |
| Green tray | 58 × 96, rim at Z 40 | (135.230, 17.235, —) |
| Blue tray | 58 × 96, rim at Z 40 | (−141.421, 160.421, —) |

The board spans X −220 to 210 and Y −150 to 250. A 400 mm square
was considered first. The 430 mm width retains perimeter room around the
extended red tray after its second slot moved outward to preserve the
saved-arm clearance. The board's bottom meets the world ground at Z 0.
The pedestal, pickup deck and tray bases start at Z 8, on the board.
The pedestal has a 0.5 mm collision seam beneath the robot base at Z 50.
The arm's fixed mount and reference frame remain at (0, 0, 50).
Pickup surface Z is 40. All tray floors are at Z 26 with 5 mm walls.
The 10 mm grid, slot outlines, labels and four 24 mm reference patterns
are visual only. The reference centres are (−201, −131), (−201, 231),
(191, −131) and (191, 231), all on the board's top. The patterns are
distinct visual landmarks for future calibration.

The teal pickup marks identify five evidence-derived candidate
centres. Grid cells outside those marks are display coordinates.
The platform footprint allows room around all five cylinders, with
a minimum cylinder centre separation of 31.18 mm and at least 7.85 mm
of footprint clearance to the platform edge.

| Pickup | Colour | Initial XYZ |
| --- | --- | --- |
| 17B-14 | Green | (38.042, 135.414, 50) |
| 17B-16 | Red | (12.481, 153.268, 50) |
| 17B-13 | Blue | (−38.815, 144.074, 50) |
| Batch 19 trial 9 | Red | (87.847, 125.066, 50) |
| Batch 19 trial 17 | Blue | (−72.152, 132.995, 50) |

Trial 9's location came from a green-cylinder sort. The new red cylinder
has the same shape, mass and contact geometry. The proposed release XYZ
uses the stated XY and the checked carried centre height, approximately
75 mm. The upright nominal settled centre is Z 36.

| Slot | Target XY | Tray centre XY |
| --- | --- | --- |
| RED-1 | (−136.255, 49.593) | (−155.255, 49.593) |
| RED-2 | (−174.255, 49.593) | (−155.255, 49.593) |
| GREEN-1 | (135.230, 36.235) | (135.230, 17.235) |
| GREEN-2 | (135.230, −1.765) | (135.230, 17.235) |
| BLUE-1 | (−141.421, 141.421) | (−141.421, 160.421) |
| BLUE-2 | (−141.421, 179.421) | (−141.421, 160.421) |

## Reproduction

A fresh qualification requires operator approval and a completed
monitoring workload and fault-injection bench. Use a new managed
Gazebo session for an authorized trial. Supply one `--prior-stopped-guard ID`
for each specifically reviewed historical stop that applies to the fresh
session. The startup preserves the historical latch files.

```bash
source /opt/ros/lyrical/setup.bash
source install/local_setup.bash
export OPENBLAS_NUM_THREADS=1
station=experiments/cylinder_sorting/2026-12-06_workstation
cmake -S "$station/pose_reader" -B logs/workstation-pose-reader-build -DCMAKE_BUILD_TYPE=Release
cmake --build logs/workstation-pose-reader-build -j2
observer_dir=$(mktemp -d /tmp/workstation-observer-XXXXXX)
export WORKSTATION_OBSERVER_SOCKET="$observer_dir/poses.sock"
python3 "$station/prepare_feedback_world.py" \
  /opt/ros/lyrical/opt/gz_sim_vendor/share/gz/gz-sim/worlds/empty.sdf \
  "$observer_dir/empty.sdf" logs/workstation-pose-reader-build/libworkstation_pose_observer.so \
  "$WORKSTATION_OBSERVER_SOCKET"
scripts/start_sim.sh --no-scene --robot-model realistic --actuator-profile provisional \
  --controller-profile gain-0.2 --performance-profile velocity-1 \
  --observer-world "$observer_dir/empty.sdf"
three="logs/workstation-three-$(date -u +%Y%m%dT%H%M%SZ)"
python3 "$station/station.py" "$three"
python3 "$station/capture.py" "$three" before
python3 "$station/station.py" "$three" --execute-plan
python3 "$station/capture.py" "$three" after
scripts/stop_sim.sh
```

The first command using `station.py` stages all objects, verifies the
Gazebo and MoveIt scene, and performs planning-only checks. Inspect
`status.json` and `planning.json`. Execution requires
`PLAN_ONLY_PASSED`, the same simulator session, the same fixtures and
identities, and a fresh synchronized scene. The private sequence
checks pickup, carry, opening, and the vertical retreat and timed return
against predicted prior drops. The live sequence verifies measured
release and settled poses, monitors all stationary fixtures and passive
cylinders, and rechecks the return against the actual settled pose.
The qualified arm and gripper protection limits apply throughout.
A stop leaves the scene and evidence available for review.

After a completed three-cylinder qualification, stage the five-cylinder
layout in a new guarded session started with the same options. Pass the
three-cylinder evidence directory to the five-cylinder execution command.
A claim in that directory records whether the five-cylinder motion
attempt has started.

```bash
five="logs/workstation-five-$(date -u +%Y%m%dT%H%M%SZ)"
python3 "$station/station.py" "$five" --count 5
python3 "$station/capture.py" "$five" before
python3 "$station/station.py" "$five" --count 5 --execute-plan --qualified-three "$three"
python3 "$station/capture.py" "$five" after
scripts/stop_sim.sh
```

The graphic client captures native Gazebo images while the arm is still.
Each invocation closes its own client. Keep it closed during sorting to
leave memory and CPU available to the simulation and guard.

## Qualification outcome

See the [baseline record and images](REPORT.md) and the [lift timing
investigation](LIFT_DIAGNOSTIC.md) for both protected stops. Commit
`992006f` preserves the integrated workstation before live qualification.
The [corrected lift timing run](CARRY_STOP.md) passed both lift gates
and stopped on the existing attachment check during carry. The
integrated workstation has no completed placement. The [carry timing
investigation](CARRY_ALIGNMENT.md) records the isolated monitor,
stationary commissioning and protected live freshness stop. The commands above reproduce the workflow if a new
motion qualification is authorized. For a design-only image of all five
cylinder positions, use the same sourced shell and run:

```bash
python3 "$station/preview.py" "logs/workstation-visual-$(date -u +%Y%m%dT%H%M%SZ)"
```

This starts an isolated static Gazebo view with no physics or
controllers, captures the two views, and shuts that view down.
