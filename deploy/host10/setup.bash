#!/usr/bin/env bash
D435I_DEPLOY_ROOT="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/../.." && pwd)"
export ROS_DOMAIN_ID=32
export ROS_LOCALHOST_ONLY=0
export PX4_MSGS_SETUP="$D435I_DEPLOY_ROOT/px4_ws/install/local_setup.bash"
export PX4_AGENT_BIN=/usr/local/bin/MicroXRCEAgent
source /opt/ros/humble/setup.bash
source /home/khadas/d435i_vins_px4_uav/rs_ws/install/local_setup.bash
source "$PX4_MSGS_SETUP"
source "$D435I_DEPLOY_ROOT/vins_ws/install/local_setup.bash"
source "$D435I_DEPLOY_ROOT/control_ws/install/local_setup.bash"
