#!/usr/bin/env bash
# Source from build/start scripts with nounset temporarily disabled.
CONTROL_WS_ROOT="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
source /opt/ros/humble/setup.bash
source "${PX4_MSGS_SETUP:-$CONTROL_WS_ROOT/../vins_ws/build/px4_msgs_overlay/install/local_setup.bash}"
# Host_10 has apriltag_msgs in /opt/ros/humble. The observation laptop also has
# a previously extracted ROS dependency prefix, usable without system changes.
if [[ ! -f /opt/ros/humble/share/apriltag_msgs/package.xml && -z ${APRILTAG_PREFIX:-} && -d $CONTROL_WS_ROOT/../../rtabmap_ws/deps/opt/ros/humble/share/apriltag_msgs ]]; then
  APRILTAG_PREFIX="$CONTROL_WS_ROOT/../../rtabmap_ws/deps/opt/ros/humble"
fi
if [[ -n ${APRILTAG_PREFIX:-} ]]; then
  export CMAKE_PREFIX_PATH="$APRILTAG_PREFIX${CMAKE_PREFIX_PATH:+:$CMAKE_PREFIX_PATH}"
  export AMENT_PREFIX_PATH="$APRILTAG_PREFIX${AMENT_PREFIX_PATH:+:$AMENT_PREFIX_PATH}"
  export LD_LIBRARY_PATH="$APRILTAG_PREFIX/lib${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}"
  export PYTHONPATH="$APRILTAG_PREFIX/local/lib/python3.10/dist-packages${PYTHONPATH:+:$PYTHONPATH}"
fi
