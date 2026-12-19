#!/usr/bin/env bash
set -eo pipefail
SCRIPT_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
ID="${1:?用法：start_tracking.sh 标签ID 标签实测边长米 [ROS参数]}"
SIZE="${2:?必须填写标签实测边长（米）}"
shift 2
exec "$SCRIPT_DIR/start_control.sh" apriltag_follow_pid \
  --ros-args -p tag_id:="$ID" -p tag_size_m:="$SIZE" "$@"
