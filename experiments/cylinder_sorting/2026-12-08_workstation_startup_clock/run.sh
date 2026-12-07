#!/usr/bin/env bash
set -eo pipefail
cd /home/yash/autonomous_pick_place_ws
source /opt/ros/lyrical/setup.bash
source install/local_setup.bash
set -u
export RMW_IMPLEMENTATION=rmw_fastrtps_cpp OPENBLAS_NUM_THREADS=1
run=$(realpath -m -- "${1:?Fresh logs directory required}")
reviewed=$(realpath -e -- "${2:?Exact reviewed guard list required}")
mode=${3:---dry-run}
profile=${4:-}
variant=${5:-}
[[ $mode == --dry-run || $mode == --launch ]]
[[ -z $profile || $profile == --preupdate ]]
[[ -z $variant || ( $variant == --initial-arm && $profile == --preupdate ) ]]
[[ $# -le 5 ]]
[[ $run == "$PWD"/logs/* && ! -e $run ]]
source scripts/sim_common.sh
[[ -z $(running_sim) ]]
[[ -z $(find logs/sim-processes -maxdepth 1 -name '*.tsv' -print -quit) ]]
mkdir -- "$run"
scope=$(mktemp -d /tmp/ws-startup-clock-XXXXXX)
printf '%s\n' "$scope" > "$run/socket-dir.txt"
cp -- "$reviewed" "$run/reviewed-guards.txt"
if [[ -f ${reviewed%/*}/latches.sha256 ]]; then
    sha256sum --check --status "${reviewed%/*}/latches.sha256"
fi
python3 - "$run/reviewed-guards.txt" <<'PY'
from pathlib import Path
import json,re,sys
root=Path('logs/actuator-guard')
ids=Path(sys.argv[1]).read_text().splitlines()
pending={p.parent.name for p in root.glob('*/fault_pending')}
assert len(set(ids))==len(ids) and pending==set(ids),pending^set(ids)
for identity in ids:
    assert re.fullmatch(r'[0-9]{8}T[0-9]{6}Z-[0-9]+', identity)
    records=[root/identity/n for n in ('watchdog_latch.json','emergency_latch.json') if (root/identity/n).is_file()]
    assert records and all(json.loads(path.read_text()) for path in records),identity
PY

base=experiments/cylinder_sorting
study="$base/2026-12-08_workstation_startup_clock"
station="$base/2026-12-06_workstation"
lifecycle="$base/2026-12-06_subscriber_lifecycle"
build=/tmp/native-repro-RTkTYr/native-tools
clock_library="$HOME/workstation-sim-clock-build/server-lib/libcontroller_manager.so"
transport="$HOME/workstation-transport-reply-build/server-lib/libgz-transport.so.15.1.0"
printf '%s  %s\n' bbb2a28f63b7f6160c30e8d8232b3d8bb935170ab1c081644d5a1c1495998839 "$clock_library" \
  8f5bc718c8bef08e1d5b3647f0df006455232d29a8628b5cb4fe584d174a2454 "$transport" |
  sha256sum --check - > "$run/library-checksums.txt"
test -x "$build/receivers/native_timing" && test -x "$build/receivers/guest_clock"
python3 "$station/prepare_feedback_world.py" \
  /opt/ros/lyrical/opt/gz_sim_vendor/share/gz/gz-sim/worlds/empty.sdf "$run/world.sdf" \
  --progression "$build/observer/libworkstation_progression.so" "$scope/phase.sock"
world="$run/world.sdf"
if [[ $variant == --initial-arm ]]; then
    world="$run/initial-arm.sdf"
    python3 "$base/2026-12-08_workstation_initial_arm/prepare_world.py" "$run/world.sdf" "$world"
fi
flags=()
while IFS= read -r id; do flags+=(--prior-stopped-guard "$id"); done < "$run/reviewed-guards.txt"
launch=(scripts/start_sim.sh --no-scene --headless --robot-model realistic --actuator-profile provisional
        --controller-profile gain-0.2 --performance-profile velocity-1 --observer-world "$world"
        --sim-controller-clock "$clock_library" --sim-transport-library "$transport" "${flags[@]}")
if [[ $variant == --initial-arm ]]; then launch+=(--initial-arm); fi
phase=(python3 "$study/record.py" phases "$run/phases.bin" "$run/phase.ready" --socket "$scope/phase.sock")
if [[ -n $profile ]]; then
    profiler="$HOME/workstation-preupdate-build/cmake/libworkstation_preupdate_profile.so"
    printf '%s  %s\n' f4ef43bfc0cd416157b8036958a4c059e95a1f91118b7e9eb352033d170f515b "$profiler" \
        f1be691b0a02787183e285391b3ed49e3586b3c78ec8513f81c136cc7d9bdc8f \
        /opt/ros/lyrical/opt/gz_sim_vendor/lib/libgz-sim.so.10.5.0 |
        sha256sum --check - > "$run/preupdate-build-checksums.txt"
    launch+=(--server-wait-profiler "$profiler" "$scope/wait.sock")
    wait_trace=(python3 "$study/record.py" preupdate "$run/phases.waits.txt" "$run/preupdate.ready"
                --socket "$scope/wait.sock")
fi
gazebo=(python3 "$study/record.py" gazebo-clock "$run/gazebo-clock.jsonl" "$run/gazebo-clock.ready")
native=("$build/receivers/native_timing" "$run/native-early.txt" 400 startup_clock_native)
production=(python3 "$lifecycle/production_timing.py" "$run/production-early.txt" 400)
heartbeat=("$build/receivers/guest_clock" "$run/guest-clock.txt" 400)
{
    printf '%s\n' 'Prepare the recorders before requesting simulator startup.'
    printf '  %q' "${phase[@]}"; printf '\n'
    if [[ -n $profile ]]; then
        printf '  %q' "${wait_trace[@]}"; printf '\n'
        printf '%s\n' 'Require the PreUpdate wait socket before simulator startup.'
    fi
    if [[ $variant == --initial-arm ]]; then
        printf '%s\n' 'Start robot_state_publisher and the clock bridge after all listeners are ready.' \
            'Verify the latched description, then launch Gazebo with the arm in the world. Omit the spawn action.'
    fi
    printf '  %q' "${gazebo[@]}"; printf '\n'
    printf '  %q' "${native[@]}"; printf '\n'
    printf '  %q' "${production[@]}"; printf '\n'
    printf '  %q' "${heartbeat[@]}"; printf '\n'
    printf '%s\n' 'Require phase socket, Gazebo subscription registration, ROS receiver registration and guest heartbeat.'
    printf '%s\n' 'Use managed startup and verified immediate shutdown after startup completes.'
    printf '  %q' "${launch[@]}"; printf '\n'
} > "$run/commands.txt"
if [[ $mode == --dry-run ]]; then
    "${launch[@]}" --dry-run
    exit
fi

mark() { python3 -c 'import time,sys; print(time.monotonic_ns(),sys.argv[1])' "$1" >> "$run/timeline.txt"; }
children=()
started=0
guard=
manifest=
cleanup() {
    local status=$?
    trap - EXIT
    mark capture_stop_requested
    if (( started )); then
        shopt -s nullglob
        local manifests=(logs/sim-processes/*.tsv)
        if [[ -z $manifest && ${#manifests[@]} == 1 ]]; then
            manifest=${manifests[0]}
            cp -- "$manifest" "$run/manifest-evidence.tsv"
            [[ ! -r ${manifest%.tsv}.guard ]] || guard=$(cat "${manifest%.tsv}.guard")
        fi
        scripts/stop_sim.sh > "$run/shutdown.log" 2>&1 || status=1
    fi
    for child in "${children[@]}"; do
        kill -TERM "$child" 2>/dev/null || true
    done
    for child in "${children[@]}"; do
        wait "$child" 2>/dev/null || true
    done
    if (( status == 0 && started )); then
        if [[ ! -s $run/gazebo-clock.jsonl || ! -s $run/phases.bin ]]; then
            printf '%s\n' 'Required Gazebo clock or phase capture is empty.' >&2
            status=1
        fi
        if [[ -n $profile ]] && ! grep -Eq ' preupdate_(coverage|slow) ' "$run/phases.waits.txt"; then
            printf '%s\n' 'No PreUpdate coverage or slow packet was recorded.' >&2
            status=1
        fi
    fi
    if [[ -n $guard ]]; then cp -a -- "$guard" "$run/guard-evidence"; fi
    if [[ -n $manifest ]]; then
        find logs -maxdepth 1 -type f -name "$(basename "${manifest%.tsv}")-*.log" \
             -exec cp -t "$run/" -- {} +
    fi
    printf '%s\n' "$status" > "$run/experiment-exit.txt"
    exit "$status"
}
trap cleanup EXIT
trap 'exit 130' INT TERM
"${phase[@]}" > "$run/phase-record.log" 2>&1 & children+=("$!")
if [[ -n $profile ]]; then
    "${wait_trace[@]}" > "$run/preupdate-record.log" 2>&1 & children+=("$!")
fi
"${gazebo[@]}" > "$run/gazebo-clock-record.log" 2>&1 & children+=("$!")
"${native[@]}" > "$run/native.log" 2>&1 & children+=("$!")
"${production[@]}" > "$run/production.log" 2>&1 & children+=("$!")
"${heartbeat[@]}" > "$run/guest.log" 2>&1 & children+=("$!")
ready() {
    if [[ -n $profile ]]; then
        [[ -S $scope/wait.sock && -s $run/preupdate.ready ]] || return 1
    fi
    [[ -S $scope/phase.sock && -s $run/phase.ready && -s $run/gazebo-clock.ready ]] &&
        grep -q registered "$run/native-early.txt.events" 2>/dev/null &&
        grep -q registered "$run/production-early.events" 2>/dev/null &&
        [[ $(wc -l < "$run/guest-clock.txt") -ge 2 ]]
}
for ((attempt=0; attempt<100; attempt++)); do
    if ready; then break; fi
    kill -0 "${children[@]}"
    sleep .1
done
ready
kill -0 "${children[@]}"
mark recorders_ready
mark simulator_start
started=1
"${launch[@]}" > "$run/startup.log" 2>&1
mark guard_ready
shopt -s nullglob
manifests=(logs/sim-processes/*.tsv)
[[ ${#manifests[@]} == 1 ]]
manifest=${manifests[0]}
cp -- "$manifest" "$run/manifest-evidence.tsv"
guard=$(cat "${manifest%.tsv}.guard")
[[ ! -e $guard/fault_pending && -s $run/phases.bin ]]
if [[ -n $profile ]]; then
    server=$(awk '$1=="gazebo-server" {print $2}' "$manifest")
    grep 'libworkstation_preupdate_profile[.]so' "/proc/$server/maps" > "$run/preupdate-maps.txt"
    test "$(awk '{sub(/^[^/]+/, "");print}' "$run/preupdate-maps.txt" | sort -u)" = "$profiler"
fi
test "$(cat "$guard/stationary-clock-study")" = "$clock_library"
test "$(cat "$guard/sim-transport-library")" = "$transport"
kill -0 "${children[@]}"
mark startup_complete
