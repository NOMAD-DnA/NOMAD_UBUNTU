#!/usr/bin/env bash
# 2026-11-16 노트북 전용: 센서 녹화 재생 → Basalt VIO → VIO+GNSS 융합(drift_correction) → 실시간 화면. 보드 접속 없음.
# 사용: bash run_fusion_replay.sh <녹화 세션 폴더> [재생 배속, 기본 1.0]
set -eo pipefail
S=$(cd "${1:?녹화 세션 폴더}" && pwd); rate=${2:-1.0}
W=/home/user/nomad_laptop_test_ws/forks/gnss_drift_ws
CAL="$S/calib/oak_basalt_calib.json"; CFG=/home/user/nomad_laptop_test_ws/configs/basalt_vio_config.json
[[ -f "$CAL" && -n "$CFG" ]] || { echo "보정/설정 파일 없음"; exit 1; }
out="$S/fusion_replay_$(date +%Y%m%d_%H%M%S)"; mkdir -p "$out"
set +u; source /opt/ros/jazzy/setup.bash; source /home/user/nomad_ws/install/setup.bash; source $W/install/setup.bash; set -u
export ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-88} ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST ROS_LOG_DIR="$out/ros_log"
pids=()
cleanup() { for p in "${pids[@]}"; do kill -INT "$p" 2>/dev/null || true; done; sleep 2; for p in "${pids[@]}"; do kill -TERM "$p" 2>/dev/null || true; done; sleep 1; for p in "${pids[@]}"; do kill -KILL "$p" 2>/dev/null || true; done; }
trap cleanup EXIT INT TERM
common=(--ros-args -r __ns:=/basalt -p "calibration_file:=$CAL" -p "vio_config_file:=$CFG" -p use_sim_time:=true)
ros2 run basalt_ros vio_frontend_node "${common[@]}" -r __node:=vio_frontend -r left_image:=/oak/left/image_rect -r right_image:=/oak/right/image_rect > "$out/frontend.log" 2>&1 & pids+=($!)
ros2 run basalt_ros vio_backend_node "${common[@]}" -r __node:=vio_backend -r imu:=/oak/imu/data > "$out/backend.log" 2>&1 & pids+=($!)
ros2 run nomad_localization fusion_node --ros-args -r __node:=fusion --params-file "$W/src/nomad_localization/config/fusion_independent.yaml" \
  -p use_sim_time:=true -p imu_topic:=/zed/zed_node/imu/data -p vio_health_required:=${VIO_HEALTH:-false} > "$out/fusion.log" 2>&1 & pids+=($!)
python3 $W/tools/live_fusion_view.py > "$out/view.log" 2>&1 & pids+=($!)
ros2 bag record -o "$out/result_bag" --use-sim-time /basalt/odom /fusion/odometry /fusion/global_odometry /fusion/status /fusion/path /gps/fix /gps/quality > "$out/record.log" 2>&1 & pids+=($!)
sleep 4
echo "재생 시작 $(date +%T) rate=$rate out=$out"
ros2 bag play "$S/bag" --clock --rate "$rate" --disable-keyboard-controls \
  --topics /oak/left/image_rect /oak/right/image_rect /oak/imu/data /gps/fix /gps/quality /zed/zed_node/imu/data /zed/zed_node/imu/mag /tf_static > "$out/play.log" 2>&1
echo "재생 끝 $(date +%T). 화면은 창을 닫으면 끝납니다."
wait ${pids[3]} 2>/dev/null || true
