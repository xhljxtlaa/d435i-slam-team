#!/usr/bin/env bash
set -Ee -o pipefail
ROOT="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/../.." && pwd)"
trap 'echo FAILED > "$ROOT/build.status"' ERR
echo BUILDING > "$ROOT/build.status"
source /opt/ros/humble/setup.bash
export MAKEFLAGS=-j2
export CMAKE_BUILD_PARALLEL_LEVEL=2
cd "$ROOT/px4_ws"
colcon build --symlink-install --executor sequential --packages-select px4_msgs --cmake-args -DCMAKE_BUILD_TYPE=Release
export PX4_MSGS_SETUP="$ROOT/px4_ws/install/local_setup.bash"
source "$PX4_MSGS_SETUP"
cd "$ROOT/vins_ws"
colcon build --symlink-install --executor sequential --packages-select camera_models vins --cmake-args -DCMAKE_BUILD_TYPE=Release
"$ROOT/control_ws/build.sh"
source "$ROOT/deploy/host10/setup.bash"
/usr/bin/python3 "$ROOT/control_ws/src/px4_hold_test/test/integration.py"
/usr/bin/python3 "$ROOT/control_ws/src/px4_hold_test/test/tracking_integration.py"
PYTHONPATH="$ROOT/vins_ws/tools${PYTHONPATH:+:$PYTHONPATH}" /usr/bin/python3 -c 'import px4_bridge, px4_observe; print("Bridge and observer imports OK")'
ldd "$ROOT/vins_ws/install/vins/lib/vins/vins_node" > "$ROOT/vins-linkage.txt"
if grep -q 'not found' "$ROOT/vins-linkage.txt"; then
  cat "$ROOT/vins-linkage.txt"
  exit 1
fi
ln -sfn "$ROOT" /home/khadas/d435i_deployed
echo VERIFIED > "$ROOT/build.status"
