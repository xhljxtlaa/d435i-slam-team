#!/usr/bin/env bash
set -Ee -o pipefail
WS="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
source "$WS/environment.bash"
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-32}"
export ROS_LOCALHOST_ONLY="${ROS_LOCALHOST_ONLY:-0}"
exec /usr/bin/python3 "$WS/src/px4_hold_test/scripts/apriltag_pid_tuner.py" --output-dir "$WS/output/tuning_$(date +%Y%m%d_%H%M%S)_$$" "$@"
