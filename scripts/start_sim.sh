#!/usr/bin/env bash
set -euo pipefail
# shellcheck source=./sim_common.sh
source "$(dirname -- "${BASH_SOURCE[0]}")/sim_common.sh"

scene=cylinder
robot_model=baseline
actuator_profile=baseline
performance_profile=reference
controller_profile=reference
guard_enabled=0
prior_guards=()
headless=1
skip_scene=0
dry=0
world=empty.sdf
wait_profiler=
wait_socket=
while (( $# )); do
    case $1 in
        --headless) headless=1 ;;
        --guarded) guard_enabled=1 ;;
        --prior-stopped-guard)
            (( $# >= 2 )) || fail "Give a specific stopped guard session ID."
            prior_guards+=("$2")
            shift ;;
        --gui) headless=0 ;;
        --no-scene) skip_scene=1 ;;
        --dry-run) dry=1 ;;
        --observer-world)
            (( $# >= 2 )) || fail "Give the generated Gazebo observer world path."
            world=$(realpath -e -- "$2") || fail "Observer world is missing."
            [[ -f $world && $world == *.sdf ]] || fail "Observer world must be an SDF file."
            shift ;;
        --server-wait-profiler)
            (( $# >= 3 )) || fail "Give the built wait profiling library and an absolute socket path."
            wait_profiler=$(realpath -e -- "$2") || fail "Wait profiling library is missing."
            wait_socket=$3
            [[ -f $wait_profiler && $wait_profiler == *.so && $wait_socket == /* ]] ||
                fail "Wait profiling requires a shared library and absolute socket path."
            shift 2 ;;
        --scene)
            (( $# >= 2 )) || fail "Give --scene cube or --scene cylinder."
            scene=$2
            shift ;;
        --controller-profile)
            (( $# >= 2 )) || fail "Give a controller profile."
            controller_profile=$2
            shift ;;
        --performance-profile)
            (( $# >= 2 )) || fail "Give a performance profile."
            performance_profile=$2
            shift ;;
        --actuator-profile)
            (( $# >= 2 )) || fail "Give --actuator-profile baseline or provisional."
            actuator_profile=$2
            shift ;;
        --robot-model)
            (( $# >= 2 )) || fail "Give --robot-model baseline or realistic."
            robot_model=$2
            shift ;;
        --help|-h)
            printf 'Usage: %s [--headless|--gui] [--guarded] [--no-scene] [--scene cube|cylinder] [--robot-model baseline|realistic] [--actuator-profile baseline|provisional] [--performance-profile reference|velocity-0.75|velocity-1|velocity-1.5|velocity-2|velocity-3] [--controller-profile reference|gain-0.2] [--prior-stopped-guard ID] [--observer-world FILE] [--server-wait-profiler LIBRARY SOCKET] [--dry-run]\n' "$0"
            exit 0 ;;
        *) fail "Unknown option $1. Run start_sim.sh --help." ;;
    esac
    shift
done
[[ $scene == cube || $scene == cylinder ]] || fail "Unknown scene '$scene'. Choose cube or cylinder."
[[ $robot_model == baseline || $robot_model == realistic ]] || fail "Unknown robot model '$robot_model'."
[[ $actuator_profile == baseline || $actuator_profile == provisional ]] || fail "Unknown actuator profile."
[[ $actuator_profile != provisional || $robot_model == realistic ]] || fail "Provisional actuators require --robot-model realistic."
if [[ $actuator_profile == provisional ]]; then guard_enabled=1; fi
[[ $guard_enabled == 0 || $robot_model == realistic ]] || fail "The guard requires --robot-model realistic."
case $performance_profile in
    reference) ;;
    velocity-0.75|velocity-1|velocity-1.5|velocity-2|velocity-3)
        [[ $actuator_profile == provisional ]] || fail "Performance profiles require the guarded provisional actuators." ;;
    *) fail "Unknown performance profile." ;;
esac
case $controller_profile in
    reference) ;;
    gain-0.2)
        [[ $actuator_profile == provisional ]] || fail "Controller experiments require the guarded provisional actuators." ;;
    *) fail "Unknown controller profile." ;;
esac
export ROBOT_CONTROLLER_PROFILE="$controller_profile"
export ROBOT_PERFORMANCE_PROFILE="$performance_profile"
export ROBOT_MASS_PROFILE="$robot_model" ROBOT_ACTUATOR_PROFILE="$actuator_profile"
log_begin start-sim

if (( dry )); then
    printf '%s\n' "Would source $ROS_SETUP and $ROOT/install/local_setup.bash." \
        'Would refuse duplicate Gazebo, MoveIt or controller processes.' \
        "Would start the server with: gz sim -s -r $world"
    printf 'Would use robot mass profile: %s; actuator profile: %s\n' "$robot_model" "$actuator_profile"
    printf 'Would use performance profile: %s; controller profile: %s\n' "$performance_profile" "$controller_profile"
    if [[ -n $wait_profiler ]]; then printf 'Would enable passive condition-wait timing in Gazebo only.\n'; fi
    if (( ! headless )); then printf '%s\n' 'Would start the separate window with: gz sim -g'; fi
    printf '%s\n' "Would launch $SCRIPTS/split_gazebo_robot.launch.py and wait for all controllers." \
        'Would run: ros2 launch six_dof_robot_moveit_config move_group.launch.py allow_trajectory_execution:=false'
    if (( skip_scene )); then printf '%s\n' 'Would leave the user scene empty.'
    else printf 'Would restore the %s scene after MoveIt responds.\n' "$scene"; fi
    exit 0
fi

if [[ $actuator_profile == provisional ]] && [[ -d $LOG_ROOT/actuator-guard ]]; then
    # This accepts only exact, explicitly named historical stopped sessions;
    # their latch and pending files remain untouched.
    while IFS= read -r pending; do
        session=$(basename -- "$(dirname -- "$pending")")
        matched=0
        for allowed in "${prior_guards[@]}"; do
            [[ $allowed =~ ^[0-9]{8}T[0-9]{6}Z-[0-9]+$ ]] || fail "Invalid stopped guard session ID."
            [[ $allowed == "$session" ]] && matched=1
        done
        (( matched )) || fail "Prior actuator emergency $session remains latched; it was not explicitly identified."
        folder=$(dirname -- "$pending")
        [[ -f $folder/emergency_latch.json || -f $folder/watchdog_latch.json ]] || fail "Prior guard lacks a durable fault record."
    done < <(find "$LOG_ROOT/actuator-guard" -name fault_pending -type f -print)
fi

source_workspace
cd -- "$ROOT"
exec 9>"$LOG_ROOT/sim.lock"
flock -n 9 || fail "Another startup or shutdown is running. Wait for it to finish."
existing=$(running_sim)
if [[ -n $existing ]]; then
    printf '%s\n' "$existing"
    fail "Simulation or controller processes already exist. Run scripts/status.sh, then stop the old session before starting another."
fi
if timeout 8s ros2 node list --no-daemon 2>/dev/null | grep -E '^/(move_group|controller_manager)$'; then
    fail "The ROS graph already has a controller manager or MoveIt. Run scripts/status.sh and use the existing session."
fi
if (( ! skip_scene )) && [[ $scene == cylinder ]]; then
    python3 "$SCRIPTS/restore_cylinder_scene.py" --check-config ||
        fail "The cylinder layout is incomplete. Use --scene cube or --no-scene until basket sites are validated."
fi

available=$(awk '/^MemAvailable:/ {print $2}' /proc/meminfo)
if (( available < 1048576 )); then
    fail "Available memory is below 1 GiB; startup is stopped."
fi
if (( available < 1572864 )); then
    printf '%s\n' 'Warning: Available memory is below 1.5 GiB. Close unused VM applications if startup stalls.'
fi

robot_share=$(ros2 pkg prefix --share six_dof_robot_description) ||
    fail "The robot description package is missing. Rebuild and source the workspace."
resource_parent=$(dirname -- "$robot_share")
GZ_SIM_RESOURCE_PATH="$resource_parent${GZ_SIM_RESOURCE_PATH:+:$GZ_SIM_RESOURCE_PATH}"
export GZ_SIM_RESOURCE_PATH

state_dir=$LOG_ROOT/sim-processes
mkdir -p -- "$state_dir"
manifest=$state_dir/$timestamp.tsv
: > "$manifest"

spawn() {
    local name=$1 pid tick pgid i
    shift
    # Close the startup lock descriptor in the long-lived children.
    setsid "$@" 9>&- > "$LOG_ROOT/$timestamp-$name.log" 2>&1 < /dev/null &
    pid=$!
    for ((i=0; i<30; i++)); do
        pgid=$(ps -o pgid= -p "$pid" | tr -d ' ') || true
        if [[ $pgid == "$pid" ]] && tick=$(owned_start_tick "$pid"); then
            printf '%s\t%s\t%s\n' "$name" "$pid" "$tick" >> "$manifest"
            printf 'Started %s, PID %s.\n' "$name" "$pid"
            return
        fi
        sleep .05
    done
    fail "$name failed to start as an owned process. Check $LOG_ROOT/$timestamp-$name.log and use scripts/stop_sim.sh."
}

if [[ -n $wait_profiler ]]; then
    spawn gazebo-server env "LD_PRELOAD=$wait_profiler${LD_PRELOAD:+:$LD_PRELOAD}" \
        "WORKSTATION_WAIT_TRACE_SOCKET=$wait_socket" gz sim -s -r "$world"
else
    spawn gazebo-server gz sim -s -r "$world"
fi
wait_for_probe gazebo 75 Gazebo || fail "Gazebo did not respond. Read its server log, then run scripts/stop_sim.sh before retrying."
if (( ! headless )); then spawn gazebo-client gz sim -g; fi
spawn robot-stack ros2 launch "$SCRIPTS/split_gazebo_robot.launch.py"
wait_for_probe controllers 150 'all three controllers' || fail "The three controllers did not become active. Read the robot-stack and server logs and stop this session before retrying."
spawn moveit ros2 launch six_dof_robot_moveit_config move_group.launch.py allow_trajectory_execution:=false
wait_for_probe moveit 100 'MoveIt services' || fail "MoveIt did not become reachable. Read the MoveIt log and stop this session before retrying."

if (( guard_enabled )); then
    guard_dir="$LOG_ROOT/actuator-guard/$timestamp"
    mkdir -p -- "$guard_dir"
    if (( ${#prior_guards[@]} )); then
        printf '%s\n' "${prior_guards[@]}" > "$guard_dir/prior-stopped-guards.txt"
    fi
    printf '%s\n' "$guard_dir" > "${manifest%.tsv}.guard"
    spawn actuator-watchdog python3 "$ROOT/experiments/cylinder_sorting/2026-12-03_batch18b/guard_watchdog.py" --manifest "$manifest" --directory "$guard_dir"
    deadline=$((SECONDS+30))
    while (( SECONDS < deadline )); do
        if [[ -f $guard_dir/fault_pending || -f $guard_dir/emergency_latch.json || -f $guard_dir/watchdog_latch.json ]]; then
            flock -u 9
            "$SCRIPTS/stop_sim.sh" || true
            fail "Actuator guard latched a startup fault; inspect $guard_dir."
        fi
        if [[ -f $guard_dir/guard_ready.json && -f $guard_dir/guard_heartbeat.json ]]; then
            if python3 "$SCRIPTS/guard_probe.py" "$ROOT" "$robot_model" "$actuator_profile"; then break; fi
        fi
        sleep .2
    done
    if (( SECONDS >= deadline )); then
        flock -u 9
        "$SCRIPTS/stop_sim.sh" || true
        fail "Actuator guard readiness was not established; inspect $guard_dir."
    fi
fi

if (( ! skip_scene )); then
    if [[ $scene == cube ]]; then
        python3 "$ROOT/experiments/yaw_sweep/restore_scene.py" ||
            fail "The cube scene restore failed. Run scripts/status.sh and inspect the messages above before retrying."
    else
        python3 "$SCRIPTS/restore_cylinder_scene.py" ||
            fail "The cylinder scene restore failed. Run scripts/status.sh and inspect the messages above before retrying."
    fi
    printf 'The %s objects were restored.\n' "$scene"
else
    printf 'Scene restore was skipped.\n'
fi
printf '%s\n' 'Gazebo, all three controllers, and MoveIt are ready. MoveIt trajectory execution is disabled.' \
    'Run scripts/status.sh to inspect the scene or scripts/stop_sim.sh to shut down these processes.'
