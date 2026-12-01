#!/usr/bin/env bash
set -eo pipefail
ws=/home/user/nomad_ws
exec 9>/tmp/nomad_fusion.lock
flock -n 9 || { printf '융합 모듈이 이미 실행 중입니다.\n' >&2; exit 1; }
domain_id=${ROS_DOMAIN_ID:-59}
localhost_only=${ROS_LOCALHOST_ONLY:-0}
dds_profile=${FASTRTPS_DEFAULT_PROFILES_FILE:-$ws/config/oak_fastdds_wired.xml}
source /home/user/nomad_ros.sh
source "$ws/install/setup.bash"
export ROS_DOMAIN_ID="$domain_id" ROS_LOCALHOST_ONLY="$localhost_only"
export RMW_IMPLEMENTATION=rmw_fastrtps_cpp
if [ -f "$dds_profile" ]; then export FASTRTPS_DEFAULT_PROFILES_FILE="$dds_profile"; fi
export RMW_FASTRTPS_USE_QOS_FROM_XML=0
config=${NOMAD_FUSION_CONFIG:-$ws/config/fusion_independent.yaml}
test -f "$config" || { printf '융합 설정을 찾을 수 없습니다: %s\n' "$config" >&2; exit 2; }
exec "$ws/install/nomad_localization/lib/nomad_localization/fusion_node" --ros-args --params-file "$config" "$@"
