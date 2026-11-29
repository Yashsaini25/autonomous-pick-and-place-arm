#!/usr/bin/env bash
# Shared environment, logging and process ownership.
ROOT=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)
SCRIPTS=$ROOT/scripts
LOG_ROOT=${SORTING_LOG_DIR:-$ROOT/logs}
ROS_SETUP=${SORTING_ROS_SETUP:-/opt/ros/lyrical/setup.bash}

fail() {
    printf 'Failed: %s\n' "$*" >&2
    exit 1
}

log_begin() {
    mkdir -p -- "$LOG_ROOT" || fail "Could not create $LOG_ROOT. Choose a writable SORTING_LOG_DIR."
    timestamp=$(date -u +%Y%m%dT%H%M%SZ)-$$
    log_file=$LOG_ROOT/$1-$timestamp.log
    exec > >(tee -a "$log_file") 2>&1
    printf 'Log: %s\n' "$log_file"
}

source_workspace() {
    [[ -r $ROS_SETUP ]] || fail "ROS setup missing at $ROS_SETUP. Install ROS 2 Lyrical or set SORTING_ROS_SETUP."
    [[ -r $ROOT/install/local_setup.bash ]] || fail "Workspace setup missing. Build it from $ROOT with colcon build --symlink-install."
    # ROS setup scripts may read unset optional variables.
    set +u
    # shellcheck disable=SC1090
    source "$ROS_SETUP" || fail "ROS setup failed. Check the ROS installation."
    # shellcheck disable=SC1091
    source "$ROOT/install/local_setup.bash" || fail "Workspace setup failed. Rebuild the workspace."
    set -u
    export OPENBLAS_NUM_THREADS=1
    export ROS_LOG_DIR="$LOG_ROOT"
}

running_sim() {
    ps -eo pid=,comm=,args= | awk '
        $2 ~ /^(gz-sim|ign-gazebo|move_group|ros2_control)/ ||
        ($2 ~ /^(gz|ruby|python3?)$/ &&
         $0 ~ /(gz sim|gz-sim-main|gz-sim-server|gz-sim-gui|move_group\.launch|controller_manager.*(spawner|ros2_control_node))/) {
            print $1, $2, substr($0, index($0,$3))
        }'
}

owned_start_tick() {
    local stat
    [[ $1 =~ ^[0-9]+$ ]] && [[ -r /proc/$1/stat ]] || return 1
    stat=$(<"/proc/$1/stat") || return 1
    # Remove PID and the full parenthesized comm. starttime is field 20 after it.
    awk '{print $20}' <<< "${stat##*) }"
}

wait_for_probe() {
    local stage=$1 seconds=$2 label=$3
    local probe_limit=12 interval=14 attempt attempts started remaining duration output
    # Give each probe up to 12 seconds and reserve two seconds between probes.
    # Use fixed polling slots so the attempt count fits the stage's time budget.
    attempts=$(((seconds + interval - 1) / interval))
    started=$SECONDS
    for ((attempt=1; attempt<=attempts; attempt++)); do
        remaining=$((started + seconds - SECONDS))
        (( remaining > 0 )) || break
        duration=$((remaining < probe_limit ? remaining : probe_limit))
        printf 'Waiting for %s (attempt %d of %d)\n' "$label" "$attempt" "$attempts"
        if output=$(timeout "${duration}s" python3 "$SCRIPTS/sim_probe.py" "$stage" 2>&1); then
            printf '%s\n' "$output"
            return 0
        fi
        remaining=$((started + attempt * interval - SECONDS))
        if (( attempt == attempts )); then
            remaining=$((started + seconds - SECONDS))
        fi
        if (( remaining > 0 )); then sleep "$remaining"; fi
    done
    if [[ ${output:-} == *'Check failed:'* ]]; then
        printf '%s\n' "$output" >&2
    else
        printf 'Check failed: Timed out waiting for %s.\n' "$label" >&2
        if [[ -n ${output:-} ]]; then printf '%s\n' "$output" >&2; fi
    fi
    return 1
}
