#!/usr/bin/env bash
set -Eeuo pipefail
WS="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-32}"
set +u
source /opt/ros/humble/setup.bash
set -u
exec rviz2 -d "$WS/config/d435i/px4_compare.rviz" "$@"
