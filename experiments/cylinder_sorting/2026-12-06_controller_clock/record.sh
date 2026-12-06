#!/usr/bin/env bash
# Continuous read-only feedback capture plus the accepted stationary planning workload.
set -eo pipefail
output=${1:?Provide a fresh logs output directory.}
[[ $output == logs/* && $(realpath -m "$output") == "$PWD"/logs/* ]]
source /opt/ros/lyrical/setup.bash
source install/local_setup.bash
set -u
export OPENBLAS_NUM_THREADS=1

study=experiments/cylinder_sorting/2026-12-06_controller_clock
lifecycle=experiments/cylinder_sorting/2026-12-06_subscriber_lifecycle
station=experiments/cylinder_sorting/2026-12-06_workstation
previous=logs/workstation-memory-5gb-20261206T150644Z
phase_build="$PWD/$previous/build"
lifecycle_build=${WORKSTATION_LIFECYCLE_BUILD:-/tmp/workstation-lifecycle-build}
guard_history=logs/actuator-guard/20261206T163649Z-9357

worker=/tmp/workstation-controller-clock-build/libcontroller_clock.so
while read -r expected library; do
    readelf -n "$library" | grep -Fq "Build ID: $expected"
done < "$study/build_ids.txt"

[[ -x $lifecycle_build/native_timing && -x $lifecycle_build/guest_clock ]]
mkdir "$output"
scope=$(mktemp -d /tmp/ws-dds-XXXXXX)
printf '%s\n' "$scope" > "$output/scope.txt"
cp "$guard_history/prior-stopped-guards.txt" "$output/reviewed-guards.txt"
basename "$guard_history" >> "$output/reviewed-guards.txt"
for session in "${@:2}"; do
    [[ $session =~ ^[0-9]{8}T[0-9]{6}Z-[0-9]+$ ]]
    printf '%s\n' "$session" >> "$output/reviewed-guards.txt"
done
python3 - "$output/reviewed-guards.txt" <<'PY'
from pathlib import Path
import sys

root = Path("logs/actuator-guard")
reviewed = set(Path(sys.argv[1]).read_text().splitlines())
pending = {path.parent.name for path in root.glob("*/fault_pending")}
assert len(reviewed) >= 39 and pending == reviewed
assert all(any((root / guard / name).exists()
               for name in ("watchdog_latch.json", "emergency_latch.json")) for guard in reviewed)
assert not list(Path("logs/sim-processes").glob("*.tsv"))
PY

flags=()
while read -r session; do flags+=(--prior-stopped-guard "$session"); done < "$output/reviewed-guards.txt"
joints=()
while read -r joint; do joints+=(--joint "$joint"); done < <(
    rg "WorkstationPoseObserver" "$previous/observer/world.sdf" | rg -o '<joint>[^<]+' | sed 's/<joint>//')
[[ ${#joints[@]} == 22 ]]
stock=/opt/ros/lyrical/opt/gz_sim_vendor/share/gz/gz-sim/worlds/empty.sdf
python3 "$station/prepare_feedback_world.py" "$stock" "$output/world.sdf" \
    "$phase_build/libworkstation_pose_observer.so" "$scope/poses.sock" \
    --robot robotic_arm "${joints[@]}" \
    --progression "$phase_build/libworkstation_progression.so" "$scope/phase.sock"

started=0
jobs_to_stop=()
guard=
cleanup() {
    local status=$?
    trap - EXIT
    mark capture_stop_requested
    if [[ -n ${guest:-} ]]; then kill -TERM "$guest" 2>/dev/null || true; fi
    for child in "${jobs_to_stop[@]}"; do
        kill -INT "$child" 2>/dev/null || true
    done
    if (( started )); then
        scripts/stop_sim.sh > "$output/shutdown.log" 2>&1 || status=1
    fi
    for child in "${jobs_to_stop[@]}"; do
        wait "$child" 2>/dev/null || true
    done
    if [[ -n $guard ]]; then
        cp -a "$guard" "$output/guard-evidence"
    fi
    exit "$status"
}
mark() {
    python3 -c 'import sys,time; print(time.monotonic_ns(), *sys.argv[1:])' "$@" >> "$output/timeline.txt"
}
trap cleanup EXIT
trap 'exit 130' INT TERM

"$lifecycle_build/native_timing" "$output/native-early.txt" 660 lifecycle_native_early &
jobs_to_stop+=("$!")
python3 "$lifecycle/production_timing.py" "$output/production-early.txt" 660 &
jobs_to_stop+=("$!")
"$lifecycle_build/guest_clock" "$output/guest-clock.txt" 660 &
guest=$!
jobs_to_stop+=("$guest")
for ((i=0; i<80; i++)); do
    if rg -q registered "$output/native-early.txt.events" 2>/dev/null &&
       rg -q registered "$output/production-early.events" 2>/dev/null; then break; fi
    sleep .1
done
rg -q registered "$output/native-early.txt.events"
rg -q registered "$output/production-early.events"
export WORKSTATION_CONTROLLER_CLOCK_SOCKET="$scope/clock.sock"
python3 "$study/collect.py" "$scope/clock.sock" "$output/clock-trace.bin" &
jobs_to_stop+=("$!")
for ((i=0; i<60; i++)); do
    [[ -S $scope/clock.sock ]] && break
    sleep .1
done
[[ -S $scope/clock.sock ]]
mark simulator_start
started=1
scripts/start_sim.sh --no-scene --headless --robot-model realistic --actuator-profile provisional \
    --controller-profile gain-0.2 --performance-profile velocity-1 \
    --observer-world "$output/world.sdf" --server-wait-profiler "$worker" "$scope/wait.sock" \
    "${flags[@]}" > "$output/startup.log" 2>&1

mapfile -t manifests < <(find logs/sim-processes -maxdepth 1 -name '*.tsv')
[[ ${#manifests[@]} == 1 ]]
manifest=${manifests[0]}
cp "$manifest" "$output/manifest.tsv"
guard=$(cat "${manifest%.tsv}.guard")
[[ ! -e $guard/fault_pending ]]
server=$(awk '$1=="gazebo-server"{print $2}' "$manifest")
rg 'libcontroller_clock.so|libcontroller_manager.so|libjoint_trajectory_controller.so|libgz_ros2_control-system.so'     "/proc/$server/maps" > "$output/probe-maps.txt"
grep -q 'libcontroller_clock.so' "$output/probe-maps.txt"
mark guard_ready
python3 "$lifecycle/collect_phases.py" "$manifest" "$scope" "$output" 355 &
phases=$!
jobs_to_stop+=("$phases")
for ((i=0; i<70; i++)); do
    [[ -S $scope/phase.sock ]] && break
    kill -0 "$phases"
    sleep .1
done
[[ -S $scope/phase.sock ]]
mark stage_start
timeout 165s python3 "$station/station.py" "$output/stage" --persistent-scene-reader > "$output/stage.log" 2>&1
mark stage_done
[[ ! -e $guard/fault_pending ]]
timeout 155s python3 experiments/cylinder_sorting/2026-12-06_scene_broadcaster/stationary_workload.py \
    plan "$output/stage" "$output/planning" --persistent-scene-reader \
    > "$output/planning.log" 2>&1
mark planning_done
[[ ! -e $guard/fault_pending ]]

wait "$phases"
mark capture_complete
