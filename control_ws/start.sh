#!/usr/bin/env bash
set -Eeuo pipefail
WS="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
PROGRAM="${1:-px4_position_hold_guarded}"
if (($#)); then shift; fi
case "$PROGRAM" in
  px4_position_hold_guarded|square|apriltag_follow_pid) ;;
  *) echo '请选择 px4_position_hold_guarded、square 或 apriltag_follow_pid' >&2; exit 2 ;;
esac
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-32}"
export ROS_LOCALHOST_ONLY=0
set +u
source "$WS/environment.bash"
source "$WS/install/local_setup.bash"
set -u
mkdir -p "$WS/output"
RUN_DIR="$(mktemp -d "$WS/output/control_$(date +%Y%m%d_%H%M%S)_XXXXXX")"
exec ros2 run px4_hold_test "$PROGRAM" --ros-args -p log_directory:="$RUN_DIR" "$@"
