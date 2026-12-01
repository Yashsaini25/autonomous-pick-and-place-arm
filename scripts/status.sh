#!/usr/bin/env bash
set -euo pipefail
# shellcheck source=./sim_common.sh
source "$(dirname -- "${BASH_SOURCE[0]}")/sim_common.sh"
log_begin status
if [[ ${1:-} == --dry-run ]] && (( $# == 1 )); then
    printf '%s\n' 'Would list simulator processes, active controllers, MoveIt reachability, object poses, and the saved-start joint error.'
    exit 0
fi
(( $# == 0 )) || fail "Use scripts/status.sh or scripts/status.sh --dry-run."
source_workspace
printf '%s\n' 'Matching Gazebo, controller, and MoveIt processes'
running_sim
if running_sim | grep -Eq 'gz-sim-gui|gz sim -g'; then
    printf '%s\n' 'Display mode: GUI detected'
else
    printf '%s\n' 'Display mode: headless (no Gazebo GUI detected)'
fi
timeout 45s python3 "$SCRIPTS/sim_probe.py" status ||
    fail "Status was incomplete. Verify the session is running and check the server, robot-stack, and MoveIt logs."
