#!/usr/bin/env bash
set -eo pipefail
source "$(dirname -- "${BASH_SOURCE[0]}")/setup_course.bash"
exec /usr/bin/python3 "$COURSE_ROOT/IARC_dev/ros2_ws/src/px4_hold_test/scripts/apriltag_pid_tuner.py" "$@"
