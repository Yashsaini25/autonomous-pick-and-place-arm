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
sim_controller_clock=
sim_transport=
initial_arm=0
dds_audit=()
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
        --initial-arm) initial_arm=1 ;;
        --audit-robot-stack-dds)
            (( $# >= 3 )) || fail "Give the DDS case and the capture directory."
            [[ $2 == default-dds || $2 == udpv4 ]] || fail "Unknown DDS case."
            dds_audit_dir=$(realpath -e -- "$3") || fail "Missing DDS capture directory."
            [[ -d $dds_audit_dir && $dds_audit_dir == "$ROOT"/logs/* ]] ||
                fail "The DDS capture directory must be under the workspace logs."
            dds_audit=(python3 "$ROOT/experiments/cylinder_sorting/2026-12-08_workstation_dds_transport/check_env.py" "$2")
            shift 2 ;;
        --dry-run) dry=1 ;;
        --sim-controller-clock)
            (( $# >= 2 )) || fail "Give the tested simulation controller manager library."
            sim_controller_clock=$(realpath -e -- "$2") || fail "Controller manager library is missing."
            [[ -f $sim_controller_clock && ${sim_controller_clock##*/} == libcontroller_manager.so ]] ||
                fail "Expected the isolated libcontroller_manager.so."
            shift ;;
        --sim-transport-library)
            (( $# >= 2 )) || fail "Give the isolated Gazebo Transport candidate library."
            sim_transport=$(realpath -e -- "$2") || fail "Gazebo Transport library is missing."
            [[ -f $sim_transport && ${sim_transport##*/} == libgz-transport.so.15.1.0 ]] ||
                fail "Expected the isolated libgz-transport.so.15.1.0."
            shift ;;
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
            printf 'Usage: %s [--headless|--gui] [--guarded] [--no-scene] [--scene cube|cylinder] [--robot-model baseline|realistic] [--actuator-profile baseline|provisional] [--performance-profile reference|velocity-0.75|velocity-1|velocity-1.5|velocity-2|velocity-3] [--controller-profile reference|gain-0.2] [--prior-stopped-guard ID] [--observer-world FILE] [--server-wait-profiler LIBRARY SOCKET] [--sim-controller-clock LIBRARY] [--sim-transport-library LIBRARY] [--initial-arm] [--audit-robot-stack-dds CASE DIRECTORY] [--dry-run]\n' "$0"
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
if [[ -n $sim_controller_clock ]]; then
    [[ $actuator_profile == provisional && $headless == 1 && $skip_scene == 1 ]] ||
        fail "Simulation controller clock studies require a guarded headless launch with --no-scene."
fi
[[ -z $sim_transport || -n $sim_controller_clock ]] ||
    fail "The Gazebo Transport candidate requires the stationary --sim-controller-clock study."
(( ${#dds_audit[@]} == 0 || initial_arm )) ||
    fail "The DDS spawner audit requires the stationary initial-arm launch."
server_args=(-s -r)
if (( initial_arm )); then
    [[ -n $sim_controller_clock && $world != empty.sdf &&
       $controller_profile == gain-0.2 && $performance_profile == velocity-1 ]] ||
        fail "The initial arm requires the stationary clock study, generated observer world and matched startup profiles."
    grep -q '<model name="robotic_arm">' "$world" ||
        fail "The initial world does not contain robotic_arm."
    # Configure the world and its model plugins before the clock can advance.
    server_args+=(--wait-for-assets)
fi
server_args+=("$world")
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
        'Would refuse duplicate Gazebo, MoveIt or controller processes.'
    if (( initial_arm )); then
        printf '%s\n' "Would launch $SCRIPTS/split_gazebo_robot.launch.py robot_mode:=description first." \
            'Would require the expected transient-local /robot_description before starting the server.'
    fi
    printf '%s' 'Would timestamp and start the server with: gz sim'
    printf ' %q' "${server_args[@]}"
    printf '\n'
    printf 'Would use robot mass profile: %s; actuator profile: %s\n' "$robot_model" "$actuator_profile"
    printf 'Would use performance profile: %s; controller profile: %s\n' "$performance_profile" "$controller_profile"
    if [[ -n $wait_profiler ]]; then printf 'Would enable passive condition-wait timing in Gazebo only.\n'; fi
    if [[ -n $sim_controller_clock ]]; then
        printf 'Would load %s in the Gazebo server for stationary planning.\n' "$sim_controller_clock"
    fi
    if [[ -n $sim_transport ]]; then
        printf 'Would load %s in the Gazebo server for stationary planning.\n' "$sim_transport"
    fi
    if (( ! headless )); then printf '%s\n' 'Would start the separate window with: gz sim -g'; fi
    if (( initial_arm )); then
        printf '%s\n' "Would launch $SCRIPTS/split_gazebo_robot.launch.py robot_mode:=controllers and wait for all controllers."
        if (( ${#dds_audit[@]} )); then
            printf '%s\n' 'Would record the live robot-stack launcher identity and DDS environment, then require its clean exit.'
        fi
    else
        printf '%s\n' "Would launch $SCRIPTS/split_gazebo_robot.launch.py and wait for all controllers."
    fi
    printf '%s\n' 'Would run: ros2 launch six_dof_robot_moveit_config move_group.launch.py allow_trajectory_execution:=false'
    if (( skip_scene )); then printf '%s\n' 'Would skip automatic scene restoration.'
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

server_env=()
if [[ -n $sim_controller_clock ]]; then
    server_library_path=${sim_controller_clock%/*}
    if [[ -n $sim_transport ]]; then
        server_library_path+=:${sim_transport%/*}
    fi
    server_env+=("LD_LIBRARY_PATH=$server_library_path${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}")
fi
if [[ -n $wait_profiler ]]; then
    server_env+=("LD_PRELOAD=$wait_profiler${LD_PRELOAD:+:$LD_PRELOAD}"
                "WORKSTATION_WAIT_TRACE_SOCKET=$wait_socket")
fi
robot_launch=("$SCRIPTS/split_gazebo_robot.launch.py")
if (( initial_arm )); then
    spawn robot-description ros2 launch "$SCRIPTS/split_gazebo_robot.launch.py" robot_mode:=description
    wait_for_probe robot-description 30 'latched robot description' ||
        fail "The robot description was not verified. Stop this managed session before retrying."
    robot_launch+=(robot_mode:=controllers)
fi
python3 -c 'import time; print("gazebo_launch_mono_ns", time.monotonic_ns())'
spawn gazebo-server env "${server_env[@]}" gz sim "${server_args[@]}"
wait_for_probe gazebo 75 Gazebo || fail "Gazebo did not respond. Read its server log, then run scripts/stop_sim.sh before retrying."
if (( ! headless )); then spawn gazebo-client gz sim -g; fi
spawn robot-stack ros2 launch "${robot_launch[@]}"
if (( ${#dds_audit[@]} )); then
    robot_stack_pid=$(awk '$1 == "robot-stack" { print $2 }' "$manifest")
    "${dds_audit[@]}" "$dds_audit_dir/dds-robot-stack-live.json" --manifest "$manifest" --capture-robot-stack
fi
wait_for_probe controllers 150 'all three controllers' || fail "The three controllers did not become active. Read the robot-stack and server logs and stop this session before retrying."
if (( ${#dds_audit[@]} )); then
    deadline=$((SECONDS+10))
    while kill -0 "$robot_stack_pid" 2>/dev/null; do
        (( SECONDS < deadline )) || fail "The one-shot robot-stack launcher did not exit."
        sleep .05
    done
    robot_stack_status=0
    wait "$robot_stack_pid" || robot_stack_status=$?
    (set -o noclobber; printf '%s\n' "$robot_stack_status" > "$dds_audit_dir/dds-robot-stack-exit.txt")
    (( robot_stack_status == 0 )) || fail "The one-shot robot-stack launcher exited with status $robot_stack_status."
fi
verify_server_library() {
    local expected=$1 pattern=$2 server_pid
    local -a loaded
    server_pid=$(awk '$1 == "gazebo-server" { print $2 }' "$manifest")
    mapfile -t loaded < <(awk -v pattern="$pattern" '$0 ~ pattern {
        sub(/^[^/]+/, ""); print
    }' "/proc/$server_pid/maps" | sort -u)
    if (( ${#loaded[@]} != 1 )) || [[ ${loaded[0]} != "$expected" ]]; then
        flock -u 9
        "$SCRIPTS/stop_sim.sh" || true
        fail "Gazebo did not load only the requested library $expected."
    fi
    printf 'Verified Gazebo server library: %s\n' "$expected"
}
if [[ -n $sim_controller_clock ]]; then
    verify_server_library "$sim_controller_clock" '/libcontroller_manager[.]so([.0-9]+)?( [(]deleted[)])?$'
fi
if [[ -n $sim_transport ]]; then
    verify_server_library "$sim_transport" '/libgz-transport[.]so([.0-9]+)?( [(]deleted[)])?$'
fi
spawn moveit ros2 launch six_dof_robot_moveit_config move_group.launch.py allow_trajectory_execution:=false
wait_for_probe moveit 100 'MoveIt services' || fail "MoveIt did not become reachable. Read the MoveIt log and stop this session before retrying."

if (( guard_enabled )); then
    guard_dir="$LOG_ROOT/actuator-guard/$timestamp"
    mkdir -p -- "$guard_dir"
    if [[ -n $sim_controller_clock ]]; then
        printf '%s\n' "$sim_controller_clock" > "$guard_dir/stationary-clock-study"
    fi
    if [[ -n $sim_transport ]]; then
        printf '%s\n' "$sim_transport" > "$guard_dir/sim-transport-library"
    fi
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
