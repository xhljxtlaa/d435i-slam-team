#!/usr/bin/env bash
set -e
WS="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
source /opt/ros/humble/setup.bash
if [[ -d "$WS/build/ardupilot_python" ]]; then
  export PYTHONPATH="$WS/build/ardupilot_python${PYTHONPATH:+:$PYTHONPATH}"
fi
exec /usr/bin/python3 "$WS/tools/ardupilot_bridge.py" "$@"
