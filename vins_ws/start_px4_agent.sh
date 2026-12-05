#!/usr/bin/env bash
set -e
WS="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
source /opt/ros/humble/setup.bash
AGENT="${PX4_AGENT_BIN:-$WS/build/ardupilot_agent/MicroXRCEAgent}"
if [[ ! -x "$AGENT" ]]; then
  AGENT="$(command -v MicroXRCEAgent)" || { echo '请先安装 MicroXRCEAgent'; exit 1; }
fi
DEVICE="${1:-/dev/ttyUSB0}"
BAUD="${2:-921600}"
exec "$AGENT" serial --dev "$DEVICE" -b "$BAUD" -v 4
