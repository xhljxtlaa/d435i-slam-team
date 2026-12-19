#!/usr/bin/env bash
set -eo pipefail
source "$(dirname -- "${BASH_SOURCE[0]}")/setup_course.bash"
program="${1:-px4_position_hold_guarded}"
if (($#)); then shift; fi
case "$program" in
  px4_position_hold_guarded|square|apriltag_follow_pid) ;;
  *) echo '请选择 px4_position_hold_guarded、square 或 apriltag_follow_pid' >&2; exit 2 ;;
esac
# Use the course executable explicitly even if the caller sourced our overlay.
exec "$COURSE_INSTALL/px4_hold_test/lib/px4_hold_test/$program" "$@"
