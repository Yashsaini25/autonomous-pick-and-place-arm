#!/usr/bin/env bash
# Run passive diagnostics against an already admitted, stationary session.
set -euo pipefail
station=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)
manifest=${1:?Provide the active sim-processes manifest.}
phase_socket=${2:?Provide the phase profiler socket path.}
build=${3:?Provide the built workstation tools directory.}
output=${4:?Provide a fresh output directory.}
seconds=${5:-120}
pose_socket=${6:-}
wait_socket=${7:-}
mkdir -- "$output"
pids=()
cleanup() {
    for pid in "${pids[@]}"; do
        if kill -0 "$pid" 2>/dev/null; then
            kill "$pid" 2>/dev/null || true
        fi
    done
}
trap cleanup EXIT
sidecars=()
if [[ -n $pose_socket ]]; then
    sidecars+=(--pose-socket "$pose_socket")
fi
if [[ -n $wait_socket ]]; then
    sidecars+=(--wait-socket "$wait_socket")
fi

"$build/workstation_ros_timing" "$output/ros.txt" "$seconds" &
pids+=("$!")
"$build/workstation_guest_clock" "$output/guest-clock.txt" "$seconds" &
pids+=("$!")
python3 "$station/sample_scheduler.py" "$manifest" "$output/scheduler.jsonl" --resources --seconds "$seconds" &
pids+=("$!")
python3 "$station/capture_progression.py" "$phase_socket" "$output/phases.bin" --seconds "$seconds" "${sidecars[@]}"
for pid in "${pids[@]}"; do
    wait "$pid"
done
