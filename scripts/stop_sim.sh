#!/usr/bin/env bash
set -euo pipefail
# shellcheck source=./sim_common.sh
source "$(dirname -- "${BASH_SOURCE[0]}")/sim_common.sh"
case ${1:-} in
    '') dry=0 ;;
    --dry-run) dry=1 ;;
    *) fail "Use scripts/stop_sim.sh or scripts/stop_sim.sh --dry-run." ;;
esac
(( $# <= 1 )) || fail "Use scripts/stop_sim.sh or scripts/stop_sim.sh --dry-run."
log_begin stop-sim
exec 9>"$LOG_ROOT/sim.lock"
flock -n 9 || fail "Startup or another shutdown is running. Wait for it to finish."
shopt -s nullglob
files=("$LOG_ROOT"/sim-processes/*.tsv)
if (( ${#files[@]} == 0 )); then
    printf '%s\n' 'There are no processes registered by start_sim.sh.'
    exit 0
fi
incomplete=0
for file in "${files[@]}"; do
    manifest_ok=1
    while IFS=$'\t' read -r name pid tick; do
        [[ -n $name ]] || continue
        current=$(owned_start_tick "$pid" || true)
        if [[ $current != "$tick" || -z $current ]]; then
            if [[ $pid =~ ^[0-9]+$ ]] && kill -0 -- "-$pid" 2>/dev/null; then
                printf '%s\n' "Cannot verify the owner of process group $pid for $name. Inspect it with ps before stopping it manually."
                manifest_ok=0
            else
                printf '%s already exited.\n' "$name"
            fi
            continue
        fi
        if (( dry )); then printf 'Would stop %s and group %s.\n' "$name" "$pid"; continue; fi
        printf 'Stopping %s and its process group %s.\n' "$name" "$pid"
        kill -INT -- "-$pid" 2>/dev/null || true
        deadline=$((SECONDS+15))
        while kill -0 -- "-$pid" 2>/dev/null && (( SECONDS < deadline )); do sleep .25; done
        if kill -0 -- "-$pid" 2>/dev/null; then
            if [[ $(owned_start_tick "$pid" || true) == "$tick" ]]; then
                kill -TERM -- "-$pid" 2>/dev/null || true
                deadline=$((SECONDS+5))
                while kill -0 -- "-$pid" 2>/dev/null && (( SECONDS < deadline )); do sleep .25; done
            fi
            if kill -0 -- "-$pid" 2>/dev/null; then
                printf '%s\n' "$name exceeded the shutdown timeout. Inspect process group $pid and its log before stopping it manually."
                manifest_ok=0
            fi
        fi
    done < <(tac -- "$file")
    if (( ! dry && manifest_ok )); then rm -- "$file"; fi
    if (( ! manifest_ok )); then incomplete=1; fi
done
(( ! incomplete )) || fail "Some process groups remain or could not be verified. Run scripts/status.sh and check the log."
if (( ! dry )); then printf '%s\n' 'All registered simulation processes have stopped.'; fi
