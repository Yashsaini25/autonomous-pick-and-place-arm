#!/usr/bin/env bash
# Build destination-local diagnostics and generate a world without starting Gazebo.
set -eo pipefail
directory=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)
station="$directory/../2026-12-06_workstation"
lifecycle="$directory/../2026-12-06_subscriber_lifecycle"
source /opt/ros/lyrical/setup.bash
set -u

build=$(realpath -m -- "${1:?Usage: prepare.sh BUILD_DIR FRESH_SCOPE_DIR}")
scope=$(realpath -m -- "${2:?Provide a fresh short scope directory}")
[[ ${#scope} -le 92 ]] || { echo 'Use a shorter path for Unix sockets.' >&2; exit 2; }
mkdir -- "$scope"
stock="$(ros2 pkg prefix gz_sim_vendor)/opt/gz_sim_vendor/share/gz/gz-sim/worlds/empty.sdf"
test -r "$stock"
cmake -S "$station/pose_reader" -B "$build/observer" -DCMAKE_BUILD_TYPE=Release
cmake --build "$build/observer" --parallel 2
cmake -S "$lifecycle" -B "$build/receivers" -DCMAKE_BUILD_TYPE=Release
cmake --build "$build/receivers" --parallel 2

joints=()
for joint in joint_{1..5} gripper_joint_{1..4} gripper_guide_{left,right}_joint; do
    joints+=(--joint "$joint")
done
python3 "$station/prepare_feedback_world.py" "$stock" "$scope/world.sdf" \
    "$build/observer/libworkstation_pose_observer.so" "$scope/poses.sock" \
    --robot robotic_arm "${joints[@]}" \
    --progression "$build/observer/libworkstation_progression.so" "$scope/phase.sock"
