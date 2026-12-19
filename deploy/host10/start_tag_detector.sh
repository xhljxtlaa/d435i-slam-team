#!/usr/bin/env bash
set -Ee -o pipefail
SCRIPT_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
source "$SCRIPT_DIR/setup_course.bash"
SIZE="${1:?用法：start_tag_detector.sh 标签实测边长米，例如 0.168}"
python3 - "$SIZE" <<'PY'
import sys,math
x=float(sys.argv[1]); assert math.isfinite(x) and .01 <= x <= 2, 'Tag size must be metres'
PY
exec taskset -c 4-7 ros2 run apriltag_ros apriltag_node --ros-args \
  -r image_rect:=/camera/camera/infra1/image_rect_raw \
  -r camera_info:=/camera/camera/infra1/camera_info \
  -p family:=36h11 -p size:="$SIZE"
