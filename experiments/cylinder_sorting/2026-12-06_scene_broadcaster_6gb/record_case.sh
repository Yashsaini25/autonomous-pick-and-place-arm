#!/usr/bin/env bash
set -eo pipefail
mode=${1:?Provide stock or instrumented.}
output=${2:?Provide a fresh logs/ directory.}
[[ $mode == stock || $mode == instrumented ]]
[[ $output == logs/* && $(realpath -m "$output") == "$PWD"/logs/* ]]
source /opt/ros/lyrical/setup.bash
source install/local_setup.bash
set -u
export OPENBLAS_NUM_THREADS=1
station=experiments/cylinder_sorting/2026-12-06_workstation
study=experiments/cylinder_sorting/2026-12-06_scene_broadcaster
old=logs/workstation-memory-5gb-20261206T150644Z
build="$PWD/$old/build"
worker="$PWD/$old/worker-build/libworkstation_postupdate_profile.so"
scene_build=${WORKSTATION_SCENE_BUILD:-/tmp/workstation-scene-build}
verified=logs/actuator-guard/20261206T151832Z-8489
mkdir "$output"
scope=$(mktemp -d /tmp/ws6-scene-XXXXXX)
printf '%s\n' "$scope" > "$output/socket-dir"
cp "$verified/prior-stopped-guards.txt" "$output/reviewed-guards.txt"
basename "$verified" >> "$output/reviewed-guards.txt"
for id in "${@:3}"; do
    [[ $id =~ ^[0-9]{8}T[0-9]{6}Z-[0-9]+$ ]]
    printf '%s\n' "$id" >> "$output/reviewed-guards.txt"
done
mapfile -t ids < "$output/reviewed-guards.txt"
args=()
for id in "${ids[@]}"; do args+=(--prior-stopped-guard "$id"); done
python3 - "$output/reviewed-guards.txt" <<'PY'
from pathlib import Path
import sys
root = Path('logs/actuator-guard')
reviewed = set(Path(sys.argv[1]).read_text().splitlines())
pending = {p.parent.name for p in root.glob('*/fault_pending')}
assert pending == reviewed, (pending - reviewed, reviewed - pending)
assert all(any((root / s / f).is_file() for f in ('watchdog_latch.json', 'emergency_latch.json')) for s in reviewed)
assert not list(Path('logs/sim-processes').glob('*.tsv'))
PY
mapfile -t joints < <(sed -n 's|.*WorkstationPoseObserver.*|&|p' "$old/observer/world.sdf" | rg -o '<joint>[^<]*' | sed 's/<joint>//')
joint_args=()
for joint in "${joints[@]}"; do joint_args+=(--joint "$joint"); done
[[ ${#joints[@]} == 11 ]]
stock=/opt/ros/lyrical/opt/gz_sim_vendor/share/gz/gz-sim/worlds/empty.sdf
python3 "$station/prepare_feedback_world.py" "$stock" "$output/world.sdf" \
  "$build/libworkstation_pose_observer.so" "$scope/poses.sock" --robot robotic_arm "${joint_args[@]}" \
  --progression "$build/libworkstation_progression.so" "$scope/phase.sock"
collector=
owner_collector=
started=0
recording=
helper=
guard=
cleanup() {
    local rc=$?
    trap - EXIT
    for child in "$helper" "$recording"; do
        if [[ -n $child ]]; then
            kill -TERM "$child" 2>/dev/null || true
            wait "$child" 2>/dev/null || true
        fi
    done
    if (( started )); then
        scripts/stop_sim.sh > "$output/shutdown.log" 2>&1 || rc=1
    fi
    for trace in "$collector" "$owner_collector"; do
        if [[ -n $trace ]]; then
            kill -TERM "$trace" 2>/dev/null || true
            wait "$trace" || true
        fi
    done
    if [[ -n $guard && -d $guard ]]; then
        cp -a "$guard" "$output/guard-evidence"
    fi
    exit "$rc"
}
trap cleanup EXIT
trap 'exit 130' INT TERM
stamp() { date -u --iso-8601=ns | tr '\n' ' '; printf '%s\n' "$*" ; }
if [[ $mode != stock ]]; then
    plugin="$scene_build/libworkstation_scene_trace.so"
    gz plugin --info --plugin "$plugin" > "$output/plugin-info.txt"
    original_config=${GZ_SIM_SERVER_CONFIG_PATH:-$HOME/.gz/sim/10/server.config}
    python3 - "$original_config" "$output" "$plugin" <<'PYCONFIG'
import sys
from pathlib import Path

config, output, plugin = Path(sys.argv[1]), Path(sys.argv[2]), sys.argv[3]
stock = 'filename="gz-sim-scene-broadcaster-system"'
overlay = f'filename="{plugin}"'
world = output / "world.sdf"
for source, destination in ((world, world), (config, output / "server.config")):
    text = source.read_text()
    assert text.count(stock) == 1, source
    destination.write_text(text.replace(stock, overlay))
PYCONFIG
    export GZ_SIM_SERVER_CONFIG_PATH="$(realpath "$output/server.config")"
    transport=/opt/ros/lyrical/opt/gz_transport_vendor/lib/libgz-transport.so.15.1.0
    readelf -n "$transport" | grep -F 'Build ID: cbf9503d84c3f4a21f69fb1592bab6129cc9e56f' > "$output/transport-build.txt"
    worker="$scene_build/libworkstation_transport_owner.so"
    export WORKSTATION_OWNER_TRACE_SOCKET="$scope/owner.sock"
    python3 "$study/collect.py" "$scope/owner.sock" "$output/owner-spans.txt" --seconds 1750 &
    owner_collector=$!
    export WORKSTATION_SCENE_TRACE_SOCKET="$scope/scene.sock"
    python3 "$study/collect.py" "$scope/scene.sock" "$output/scene-spans.txt" --seconds 1750 &
    collector=$!
    for ((j=0; j<50; j++)); do
        [[ -S $scope/scene.sock ]] && break
        sleep .1
    done
    [[ -S $scope/scene.sock && -S $scope/owner.sock ]]
fi
cat /proc/meminfo > "$output/memory-before.txt"
stamp startup >> "$output/timing.txt"
started=1
scripts/start_sim.sh --no-scene --headless --robot-model realistic --actuator-profile provisional \
    --controller-profile gain-0.2 --performance-profile velocity-1 \
    --observer-world "$output/world.sdf" --server-wait-profiler "$worker" "$scope/wait.sock" \
    "${args[@]}" > "$output/startup.log" 2>&1
mapfile -t manifests < <(find logs/sim-processes -maxdepth 1 -name '*.tsv')
[[ ${#manifests[@]} == 1 ]]
manifest=${manifests[0]}
cp "$manifest" "$output/manifest.tsv"
guard=$(cat "${manifest%.tsv}.guard")
printf '%s\n' "$guard" > "$output/guard-dir"
server=$(awk '$1=="gazebo-server"{print $2}' "$manifest")
if [[ $mode != stock ]]; then
    rg 'libworkstation_scene_trace.so|libworkstation_transport_owner.so|libgz-sim-scene-broadcaster-system.so|libgz-transport.so.15.1.0'        "/proc/$server/maps" > "$output/plugin-maps.txt"
    grep -q libworkstation_scene_trace.so "$output/plugin-maps.txt"
    grep -q libworkstation_transport_owner.so "$output/plugin-maps.txt"
    ! grep -q libgz-sim-scene-broadcaster-system.so "$output/plugin-maps.txt"
    bash "$station/record_progression.sh" "$manifest" "$scope/phase.sock" "$build" \
        "$output/preflight" 8 "$scope/poses.sock" "$scope/wait.sock"
    python3 - "$output/preflight/phases.waits.txt" <<'PYCHECK'
from pathlib import Path
import sys

sys.path.insert(0, "experiments/cylinder_sorting/2026-12-06_workstation_memory_5gb")
from analyze_workers import report
with Path(sys.argv[1]).open() as trace:
    rows = [report(line) for line in trace]
assert rows and all(sum(w["callback"].endswith("::SceneBroadcaster") for w in row["workers"]) == 1
                    for row in rows), "Expected exactly one SceneBroadcaster worker"
PYCHECK
fi
stamp stage >> "$output/timing.txt"
timeout 150s python3 "$station/station.py" "$output/stage" > "$output/stage.log" 2>&1
stamp staging_complete >> "$output/timing.txt"
[[ ! -e $guard/fault_pending ]]
mark() {
    python3 -c 'import sys,time; print(time.monotonic_ns(), *sys.argv[1:])' "$@" >> "$output/windows.txt"
}
monitor_loop() {
    for (( k=1; k<=6; k++ )); do
        mark optional_status_start "$k"
        timeout 18s python3 "$study/stationary_workload.py" status "$output/stage" "$output/status-$k" || return
        mark optional_status_end "$k"
        if ((k<6)); then sleep 15; fi
    done
}
stamp monitoring_start >> "$output/timing.txt"
bash "$station/record_progression.sh" "$manifest" "$scope/phase.sock" "$build" \
    "$output/monitoring" 120 "$scope/poses.sock" "$scope/wait.sock"
stamp monitoring_end >> "$output/timing.txt"
[[ ! -e $guard/fault_pending ]]

if [[ $mode != instrumented ]]; then exit 0; fi
stamp inventory_start >> "$output/timing.txt"
timeout 30s python3 "$study/stationary_workload.py" inventory > "$output/inventory.json" 2> "$output/inventory.log"
stamp inventory_end >> "$output/timing.txt"

workload() {
    local kind=$1
    case "$kind" in
        planning|planning-optional)
            if [[ $kind == planning-optional ]]; then
                monitor_loop > "$output/optional-status.log" 2>&1 &
                optional=$!
            fi
            mark "$kind" action_start
            timeout 150s python3 "$study/stationary_workload.py" plan                 "$output/stage" "$output/$kind-private" > "$output/$kind.log" 2>&1
            mark "$kind" action_end
            if [[ $kind == planning-optional ]]; then wait "$optional"; fi
            ;;
        persistent|fresh)
            python3 "$study/scene_requests.py" --client "$kind" --count 6 --spacing 10 > "$output/$kind-requests.jsonl"
            ;;
        overlap)
            python3 "$study/scene_requests.py" --client fresh --count 3 --spacing 20 > "$output/overlap-a.jsonl" &
            left=$!
            python3 "$study/scene_requests.py" --client fresh --count 3 --spacing 20 > "$output/overlap-b.jsonl" &
            right=$!
            wait "$left"
            wait "$right"
            ;;
    esac
}
for kind in planning planning-optional persistent fresh overlap; do
    seconds=70
    [[ $kind != planning* ]] || seconds=120
    [[ ! -e $guard/fault_pending ]]
    mark "$kind" capture_start
    bash "$station/record_progression.sh" "$manifest" "$scope/phase.sock" "$build"         "$output/$kind" "$seconds" "$scope/poses.sock" "$scope/wait.sock" &
    recording=$!
    for ((j=0; j<80; j++)); do
        [[ -S $scope/phase.sock ]] && break
        kill -0 "$recording"
        sleep .1
    done
    [[ -S $scope/phase.sock ]]
    sleep 3
    # A cohort failure is recorded. The capture must still finish with the guard healthy.
    result=0
    (set -e; workload "$kind") > "$output/$kind-workload.log" 2>&1 &
    helper=$!
    wait "$helper" || result=$?
    helper=
    mark "$kind" workload_exit "$result"
    wait "$recording"
    recording=
    mark "$kind" capture_end
    [[ ! -e $guard/fault_pending ]]
    # Leave distinct capture windows and no overlapping work between cohorts.
    sleep 2
done

if [[ $mode == instrumented ]]; then
    python3 "$study/analyze_spans.py" "$output/scene-spans.txt" "$output/owner-spans.txt" > "$output/causal-check.json"
    python3 - "$output/causal-check.json" <<'PYCAUSAL'
import json
from pathlib import Path
import sys

result = json.loads(Path(sys.argv[1]).read_text())
assert result["scene_integrity"]["missing"] == 0 and result["owner_integrity"]["missing"] == 0
assert any(join["iteration"] and join["overlap_ms"] >= 90
           for join in result["results"]["joins"]), "No same-mutex SceneBroadcaster stall confirmed"
PYCAUSAL
    gate="$scope/capture.start"
    timeout 445s python3 "$study/stationary_workload.py" plan "$output/stage" \
        "$output/persistent-private" --persistent-scene-reader --repeats 3 \
        --spacing 115 --monitor-every 25 --start-gate "$gate" \
        > "$output/persistent-planning.log" 2>&1 &
    helper=$!
    for ((j=0; j<400; j++)); do
        [[ -f $scope/capture.ready ]] && break
        kill -0 "$helper"
        [[ ! -e $guard/fault_pending ]]
        sleep .1
    done
    [[ -f $scope/capture.ready ]]
    for window in 1 2 3; do
        mark "corrected-$window" capture_start
        bash "$station/record_progression.sh" "$manifest" "$scope/phase.sock" "$build" \
            "$output/corrected-$window" 120 "$scope/poses.sock" "$scope/wait.sock" &
        recording=$!
        for ((j=0; j<80; j++)); do
            [[ -S $scope/phase.sock ]] && break
            kill -0 "$recording"
            sleep .1
        done
        [[ -S $scope/phase.sock ]]
        if [[ $window == 1 ]]; then touch "$gate"; fi
        wait "$recording"
        recording=
        [[ ! -e $guard/fault_pending ]]
        mark "corrected-$window" capture_end
    done
    wait "$helper"
    helper=
fi
