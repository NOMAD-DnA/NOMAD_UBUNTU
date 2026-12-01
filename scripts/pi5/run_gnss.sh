#!/usr/bin/env bash
set -eo pipefail
ws=/home/user/nomad_ws
domain_id=${ROS_DOMAIN_ID:-59}
localhost_only=${ROS_LOCALHOST_ONLY:-0}
dds_profile=${FASTRTPS_DEFAULT_PROFILES_FILE:-$ws/config/oak_fastdds_wired.xml}
source /home/user/nomad_ros.sh
source "$ws/install/setup.bash"
export ROS_DOMAIN_ID="$domain_id" ROS_LOCALHOST_ONLY="$localhost_only"
export RMW_IMPLEMENTATION=rmw_fastrtps_cpp
if [ -f "$dds_profile" ]; then export FASTRTPS_DEFAULT_PROFILES_FILE="$dds_profile"; fi
export RMW_FASTRTPS_USE_QOS_FROM_XML=0
config=${NOMAD_GNSS_CONFIG:-$ws/config/gnss_receiver.yaml}
exec "$ws/install/nomad_gnss/lib/nomad_gnss/receiver" --ros-args --params-file "$config" "$@"
