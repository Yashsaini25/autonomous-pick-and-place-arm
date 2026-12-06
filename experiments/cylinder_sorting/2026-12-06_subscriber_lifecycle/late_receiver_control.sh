#!/usr/bin/env bash
# Start diagnostic receivers in an existing guarded session after its first complete private plan set.
set -eo pipefail
source /opt/ros/lyrical/setup.bash
source install/local_setup.bash
set -u
export OPENBLAS_NUM_THREADS=1
output=${1:?Provide the current lifecycle output directory.}
[[ $output == logs/workstation-subscriber-lifecycle-* ]]
study=experiments/cylinder_sorting/2026-12-06_subscriber_lifecycle
build=${WORKSTATION_LIFECYCLE_BUILD:-/tmp/workstation-lifecycle-build}
session=$(python3 -c 'import json,sys; print(json.load(open(sys.argv[1]))["guard_session"])' "$output/stage/status.json")
guard=logs/actuator-guard/$session
file="$output/planning/repeat-1/planning.json"
deadline=$((SECONDS + 120))
while (( SECONDS < deadline )); do
    [[ -f logs/sim-processes/$session.tsv && ! -f $guard/fault_pending ]]
    if [[ -s $file ]] && python3 -c 'import json,sys; sys.exit(not json.load(open(sys.argv[1]))["complete"])' "$file"; then
        break
    fi
    sleep 1
done
(( SECONDS < deadline ))
mark() {
    python3 -c 'import sys,time; print(time.monotonic_ns(), sys.argv[1])' "$1" >> "$output/late-control-timeline.txt"
}
mark late_readers_start
"$build/native_timing" "$output/native-late.txt" 25 lifecycle_native_late &
native=$!
python3 "$study/production_timing.py" "$output/production-late.txt" 25 &
production=$!
trap 'kill -INT "$native" "$production" 2>/dev/null || true' EXIT
wait "$native"
wait "$production"
[[ ! -f $guard/fault_pending ]]
mark late_readers_done
trap - EXIT
