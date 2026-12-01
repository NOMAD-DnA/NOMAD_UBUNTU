#!/bin/bash
set -eo pipefail
exec 9>/tmp/nomad_vio_cpp.lock
flock -n 9 || { printf 'VIO C++ session is already running.\n' >&2; exit 1; }
source /home/user/nomad_ros.sh
source /home/user/nomad_ws/install/setup.bash
export ROS_DOMAIN_ID=59 ROS_LOCALHOST_ONLY=0 RMW_IMPLEMENTATION=rmw_fastrtps_cpp
export FASTRTPS_DEFAULT_PROFILES_FILE=/home/user/nomad_ws/config/oak_fastdds_wired.xml
export RMW_FASTRTPS_USE_QOS_FROM_XML=0
unset ROS_DISCOVERY_SERVER
run_dir=/home/user/nomad_ws/log/vio_cpp_$(date +%Y%m%d_%H%M%S)_$$
mkdir -p "$run_dir/ros"
export ROS_LOG_DIR="$run_dir/ros"
printf '%s\n' "$$" > /tmp/nomad_vio_cpp.pid
printf '%s\n' "$run_dir" > /tmp/nomad_vio_cpp_run_dir
exec /home/user/nomad_ws/install/nomad_vio_session/lib/nomad_vio_session/vio_session --run-dir "$run_dir" --basalt-script /home/user/nomad_ws/scripts/run_basalt_cpp.sh "$@"
