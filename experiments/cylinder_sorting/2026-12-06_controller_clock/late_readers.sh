#!/usr/bin/env bash
# Controlled DDS joins after the existing stationary planner finishes.
set -eo pipefail
source /opt/ros/lyrical/setup.bash
source install/local_setup.bash
set -u
export OPENBLAS_NUM_THREADS=1
output=${1:?Provide the current controller-clock output directory.}
[[ $output == logs/workstation-controller-clock-* ]]
lifecycle=experiments/cylinder_sorting/2026-12-06_subscriber_lifecycle
build=${WORKSTATION_LIFECYCLE_BUILD:-/tmp/workstation-lifecycle-build}
session=$(python3 -c 'from pathlib import Path; import sys; print(Path(sys.argv[1]).read_text().splitlines()[0].split()[1])' "$output/manifest.tsv")
guard=$(find logs/sim-processes -name '*.tsv' -print)
[[ $(wc -l <<< "$guard") == 1 && -n $guard ]]
awk -v pid="$session" '$1=="gazebo-server" && $2==pid {found=1} END{exit !found}' "$guard"
latch=$(cat "${guard%.tsv}.guard")
deadline=$((SECONDS + 105))
while (( SECONDS < deadline )); do
    [[ -f $guard && ! -f $latch/fault_pending ]]
    if rg -q planning_done "$output/timeline.txt"; then break; fi
    sleep 1
done
(( SECONDS < deadline ))
mark() {
    python3 -c 'import sys,time; print(time.monotonic_ns(), sys.argv[1])' "$1" >> "$output/late-control-timeline.txt"
}
mark late_readers_start
"$build/native_timing" "$output/native-late.txt" 30 controller_clock_native_late &
native=$!
python3 "$lifecycle/production_timing.py" "$output/production-late.txt" 30 &
production=$!
trap 'kill -INT "$native" "$production" 2>/dev/null || true' EXIT
wait "$native"
wait "$production"
[[ ! -f $latch/fault_pending ]]
mark late_readers_done
trap - EXIT
