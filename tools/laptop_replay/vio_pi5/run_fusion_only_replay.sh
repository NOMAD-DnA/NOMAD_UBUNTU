#!/usr/bin/env bash
# 2026-11-19 노트북 전용: 이미 돌린 재생 결과(result_bag)의 VIO·GNSS·IMU를 다시 틀어 융합기만 재실행. VIO는 그대로(결정적), 빠른 배속 가능.
# 사용: bash run_fusion_only_replay.sh <녹화 세션> <기존 fusion_replay 폴더> [배속] ; 환경: FUSION_ARGS, OUT_TAG
set -eo pipefail
S=$(cd "${1:?녹화 세션}" && pwd); SRC=$(cd "${2:?기존 재생 폴더}" && pwd); rate=${3:-3.0}
F=/home/user/nomad_laptop_test_ws/forks/gnss_windowxy_ws
out="$S/fusion_only_$(date +%Y%m%d_%H%M%S)${OUT_TAG:-}"
[ -n "${ROS_DOMAIN_ID:-}" ] || { echo "ROS_DOMAIN_ID 지정 필요(병렬 실행)"; exit 2; }
mkdir -p "$out"
{ echo "vio_source=$SRC"; echo "rate=$rate"; echo "fusion_args=${FUSION_ARGS:-}"; } > "$out/info.txt"
set +u; source /opt/ros/jazzy/setup.bash; source /home/user/nomad_ws/install/setup.bash; source $F/install/setup.bash; set -u
export ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-89} ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST ROS_LOG_DIR="$out/ros"
pids=(); rec=
cleanup() { kill -INT "$rec" 2>/dev/null || true; for i in $(seq 1 40); do kill -0 "$rec" 2>/dev/null || break; sleep 0.5; done; for p in "${pids[@]}"; do kill -INT "$p" 2>/dev/null || true; done; sleep 2; for p in "${pids[@]}"; do kill -KILL "$p" 2>/dev/null || true; done; }
trap cleanup EXIT INT TERM
$F/install/nomad_localization/lib/nomad_localization/fusion_node --ros-args -r __node:=fusion --params-file "$F/src/nomad_localization/config/fusion_independent.yaml" \
  -p use_sim_time:=true -p imu_topic:=/zed/zed_node/imu/data -p vio_health_required:=true ${FUSION_ARGS:-} > "$out/fusion.log" 2>&1 & pids+=($!)
ros2 bag record -o "$out/result_bag" --use-sim-time /basalt/odom /fusion/odometry /fusion/global_odometry /fusion/status /gps/fix /gps/quality > "$out/record.log" 2>&1 & rec=$!; pids=($rec "${pids[@]}")
sleep 4
echo "융합만 재생 시작 $(date +%T) rate=$rate out=$out"
ros2 bag play "$(ls "$SRC"/result_bag/*.mcap | head -1)" -s mcap --clock --rate "$rate" --disable-keyboard-controls \
  --topics /basalt/odom /basalt/health /fusion/vio_epoch /gps/fix /gps/quality /zed/zed_node/imu/data /zed/zed_node/imu/mag > "$out/play.log" 2>&1
sleep 3
echo "융합만 재생 끝 $(date +%T) out=$out"
