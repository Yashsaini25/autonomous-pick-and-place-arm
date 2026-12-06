#!/usr/bin/env bash
set -euo pipefail

if [[ $# != 2 || ! $1 =~ ^[1-9][0-9]*$ || ! $2 =~ ^[1-9][0-9]{0,2}$ ]] ||
    (( $2 > 180 )); then
    echo "Usage: $0 GAZEBO_SERVER_PID SECONDS (1–180)" >&2
    exit 2
fi
transport=/opt/ros/lyrical/opt/gz_transport_vendor/lib/libgz-transport.so.15.1.0
build_id=$(readelf -n "$transport" | awk '/Build ID/ {print $3}')
if [[ $build_id != cbf9503d84c3f4a21f69fb1592bab6129cc9e56f ]]; then
    echo "Gazebo Transport build ID differs from the verified ARM64 probe addresses." >&2
    exit 1
fi
if ! awk -v library="$transport" '$6 == library {found = 1} END {exit !found}' "/proc/$1/maps"; then
    echo "The selected PID does not map the verified Gazebo Transport library." >&2
    exit 1
fi
trace=$(sed "s|@TRANSPORT@|$transport|g" "$(dirname -- "$0")/transport.bt.in")
exec bpftrace -q -p "$1" -e "$trace" "$1" "$2"
