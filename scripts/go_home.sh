#!/usr/bin/env bash
set -euo pipefail
# shellcheck source=./sim_common.sh
source "$(dirname -- "${BASH_SOURCE[0]}")/sim_common.sh"
(( $# == 1 )) || fail "Use scripts/go_home.sh --dry-run to inspect this command or --execute to authorize its motion."
log_begin go-home
case $1 in
    --dry-run)
        printf '%s\n' 'Would check the shared scene and open the gripper under feedback.' \
            'Would plan the return to the saved start, adding a checked 40 mm rise when needed.' \
            'Would revalidate the exact trajectory before sending it to arm_controller.' \
            'Would cancel on 0.02 rad arm error, controller failure, object displacement, or lost feedback.' ;;
    --execute)
        source_workspace
        python3 -u "$SCRIPTS/checked_home.py" --execute ||
            fail "The checked return stopped. Keep the robot still. Run scripts/status.sh and inspect this log before retrying." ;;
    *) fail "Use scripts/go_home.sh --dry-run or --execute." ;;
esac
