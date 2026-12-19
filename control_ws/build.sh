#!/usr/bin/env bash
set -Eeuo pipefail
WS="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
set +u
source "$WS/environment.bash"
set -u
cd "$WS"
exec colcon build --symlink-install --packages-select px4_hold_test --cmake-args -DCMAKE_BUILD_TYPE=RelWithDebInfo
