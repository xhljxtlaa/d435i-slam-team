#!/usr/bin/env bash
set -e
WS="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
source /opt/ros/humble/setup.bash
MESSAGES="${PX4_MSGS_SETUP:-$WS/build/px4_msgs_overlay/install/local_setup.bash}"
if [[ -f "$MESSAGES" ]]; then
  source "$MESSAGES"
fi
exec /usr/bin/python3 "$WS/tools/px4_bridge.py" "$@"
