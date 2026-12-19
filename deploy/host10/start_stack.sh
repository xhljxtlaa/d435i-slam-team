#!/usr/bin/env bash
set -Ee -o pipefail
SCRIPT_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
source "$SCRIPT_DIR/setup.bash"
SESSION=d435i_tested
case "${1:-start}" in
  status)
    tmux list-windows -t "$SESSION"
    exit ;;
  stop)
    for window in bridge vins camera agent; do
      tmux send-keys -t "$SESSION:$window" C-c 2>/dev/null || true
    done
    exit ;;
  start) ;;
  *) echo 'Use start, status or stop' >&2; exit 2 ;;
esac
MODE="${2:-ground}"
case "$MODE" in
  ground|flight) ;;
  *) echo 'Select ground or flight mode' >&2; exit 2 ;;
esac
if tmux has-session -t "$SESSION" 2>/dev/null; then
  echo 'Session already exists. Inspect with tmux attach -t d435i_tested.' >&2
  exit 1
fi
if pgrep -f '(^|/)(vins_node|realsense2_camera_node)( |$)|vins_px4_odometry_bridge|tools/px4_bridge.py' >/dev/null; then
  echo 'A camera, VINS or visual bridge instance is already running.' >&2
  exit 1
fi
if ! lsusb -d 8086:0b3a | grep -q .; then
  echo 'D435i USB device is required.' >&2
  exit 1
fi
DEVICE=/dev/serial/by-id/usb-1a86_USB_Serial-if00-port0
test -r "$DEVICE" && test -w "$DEVICE"
RUN_DIR="$(mktemp -d "$D435I_DEPLOY_ROOT/vins_ws/output/stack_$(date +%Y%m%d_%H%M%S)_XXXXXX")"
SOURCE_CONFIG="$D435I_DEPLOY_ROOT/hardware_calibration/realsense_stereo_imu_config.yaml"
CONFIG="$(python3 "$D435I_DEPLOY_ROOT/vins_ws/tools/prepare_runtime.py" --config "$SOURCE_CONFIG" --run-dir "$RUN_DIR")"
ln -sfn "$RUN_DIR" "$D435I_DEPLOY_ROOT/vins_ws/output/latest_stack"
python3 - "$SCRIPT_DIR" "$RUN_DIR" "$CONFIG" "$DEVICE" "$MODE" <<'PY'
import shlex
import sys
from pathlib import Path
script, run, config, device, mode = sys.argv[1:]
ground = 'true' if mode == 'ground' else 'false'
root = Path(script).resolve().parents[1]
commands = {
    'agent': [str(root / 'vins_ws/start_px4_agent.sh'), device, '921600'],
    'camera': ['ros2', 'launch', 'realsense2_camera', 'rs_launch.py', 'config_file:=' + str(root / 'deploy/host10/camera.yaml')],
    'vins': ['ros2', 'run', 'vins', 'vins_node', config],
    'bridge': [str(root / 'vins_ws/start_px4_bridge.sh'), '--ros-args', '--params-file', str(root / 'hardware_calibration/px4_mount.yaml'), '-p', 'send_to_px4:=true', '-p', 'disarmed_only:=' + ground, '-p', 'ground_pose_continuity:=' + ground],
}
for name, command in commands.items():
    body = 'source ' + shlex.quote(str(Path(script) / 'setup.bash')) + '\n'
    body += shlex.join(command) + ' 2>&1 | tee ' + shlex.quote(str(Path(run) / (name + '.log'))) + '\n'
    (Path(run) / (name + '.sh')).write_text('#!/usr/bin/env bash\nset -eo pipefail\n' + body)
PY
tmux new-session -d -s "$SESSION" -n agent "bash '$RUN_DIR/agent.sh'"
for window in camera vins bridge; do
  tmux new-window -t "$SESSION" -n "$window" "bash '$RUN_DIR/$window.sh'"
done
echo "Logs: $RUN_DIR"
echo 'tmux attach -t d435i_tested'
