#!/usr/bin/env bash
set -eo pipefail
source /opt/ros/lyrical/setup.bash
source install/local_setup.bash
export ROS_LOG_DIR=/tmp/ros_batch18b TEST_EFFORT="$1" TEST_MASS="$2" TEST_OUTPUT="$PWD/experiments/cylinder_sorting/2026-12-03_batch18b/case_$3.json"
if pgrep -x gz-sim-main >/dev/null; then echo 'Existing simulator detected'; exit 1; fi
if (( $(awk '/MemAvailable:/{print $2}' /proc/meminfo) < 1572864 )); then echo 'Insufficient preflight memory'; exit 1; fi
setsid ros2 launch "$PWD/experiments/cylinder_sorting/2026-12-03_batch18b/isolated.launch.py" > "/tmp/batch18b_$3.log" 2>&1 & runpid=$!
(while kill -0 "$runpid" 2>/dev/null; do mem=$(awk '/MemAvailable:/{print $2}' /proc/meminfo); printf '%s,%s\n' "$(date +%s)" "$mem" >> "experiments/cylinder_sorting/2026-12-03_batch18b/memory_$3.csv"; if ((mem<1048576)); then kill -INT -- -"$runpid" 2>/dev/null || true; exit 1; elif ((mem<1572864)); then echo 'WARNING available memory below 1.5 GiB' >&2; fi; sleep 1; done) & monpid=$!
trap 'kill "$monpid" 2>/dev/null || true; kill -INT -- -"$runpid" 2>/dev/null || true; wait "$runpid" 2>/dev/null || true' EXIT
sleep 16
sim_pid=$(pgrep -x gz-sim-main | head -1)
rg -o "/[^ ]*libgz-physics[^ ]*\.so[^ ]*" "/proc/$sim_pid/maps" | sort -u > "experiments/cylinder_sorting/2026-12-03_batch18b/physics_$3.txt"
timeout 25 python3 experiments/cylinder_sorting/2026-12-03_batch18b/measure.py
