#!/usr/bin/env bash
set -Ee -o pipefail
WS="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
source "$WS/environment.bash"
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-32}"
export ROS_LOCALHOST_ONLY="${ROS_LOCALHOST_ONLY:-0}"
mkdir -p "$WS/output"
RUN_DIR="$(mktemp -d "$WS/output/tracking_capture_$(date +%Y%m%d_%H%M%S)_XXXXXX")"
echo "Recording raw infrared images, detections, PID and PX4 data: $RUN_DIR"
exec ros2 bag record -o "$RUN_DIR/bag" \
  /camera/camera/infra1/image_rect_raw /camera/camera/infra1/camera_info /detections \
  /apriltag_pid/current_position /apriltag_pid/target_position /apriltag_pid/state \
  /apriltag_pid/gains_command /apriltag_pid/gains_state \
  /fmu/out/vehicle_local_position_v1 /fmu/out/vehicle_status_v1 \
  /fmu/in/trajectory_setpoint /fmu/in/offboard_control_mode /fmu/in/vehicle_command
