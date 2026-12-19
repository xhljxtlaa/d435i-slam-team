#!/usr/bin/env bash
COURSE_ROOT=/home/khadas/d435i_vins_px4_uav
COURSE_INSTALL="$COURSE_ROOT/IARC_dev/ros2_ws/install"
source /opt/ros/humble/setup.bash || return
source "$COURSE_INSTALL/local_setup.bash" || return
export ROS_DOMAIN_ID=32
export ROS_LOCALHOST_ONLY=0
