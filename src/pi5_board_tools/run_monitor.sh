#!/usr/bin/env bash
set -eo pipefail
source /home/user/nomad_ros.sh
source /home/user/nomad_ws/install/setup.bash
export ROS_DOMAIN_ID=59 ROS_LOCALHOST_ONLY=0 RMW_IMPLEMENTATION=rmw_fastrtps_cpp
export FASTRTPS_DEFAULT_PROFILES_FILE=/home/user/nomad_ws/config/oak_fastdds_wired.xml
export RMW_FASTRTPS_USE_QOS_FROM_XML=0
exec /home/user/nomad_ws/tools/visual_trial_20261106/build_monitor_probe/nomad_monitor_probe --mode pi
