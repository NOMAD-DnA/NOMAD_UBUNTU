#!/usr/bin/env bash
# 2026-11-16 노트북 전용: 센서 녹화 재생 → Basalt VIO → VIO+GNSS 융합(drift_correction) → 실시간 화면. 보드 접속 없음.
# 사본(2026-11-16): 보정 파일·뷰어를 인자로. 사용: bash run_fusion_replay_cal.sh <세션> <보정 json> [배속]
set -eo pipefail
S=$(cd "${1:?녹화 세션 폴더}" && pwd); CALARG=$(readlink -f "${2:?보정 json}"); rate=${3:-1.0}
W=/home/user/nomad_laptop_test_ws/forks/gnss_windowxy_ws
CAL="$CALARG"; CFG=/home/user/nomad_laptop_test_ws/configs/basalt_vio_config.json
[[ -f "$CAL" && -n "$CFG" ]] || { echo "보정/설정 파일 없음"; exit 1; }
out="$S/fusion_replay_$(date +%Y%m%d_%H%M%S)${OUT_TAG:-}"; mkdir -p "$out"; echo "calib=$CAL" > "$out/info.txt"
# 남은 노드 확인(2026-11-16 사고: 00:51 fusion_node가 남아 출력이 섞임) — 있으면 시작하지 않음
if pgrep -f "^/[^ ]*(basalt_ros/vio_frontend_node|basalt_ros/vio_backend_node|nomad_localization/fusion_node)( |$)" >/dev/null; then echo "남은 VIO/융합 노드가 있어 중단:"; pgrep -af "^/[^ ]*(basalt_ros/vio_frontend_node|basalt_ros/vio_backend_node|nomad_localization/fusion_node)( |$)"; rmdir "$out" 2>/dev/null; exit 2; fi
set +u; source /opt/ros/jazzy/setup.bash; source /home/user/nomad_ws/install/setup.bash; source $W/install/setup.bash; set -u
export ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-88} ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST ROS_LOG_DIR="$out/ros_log"
pids=()
cleanup() { for p in "${pids[@]}"; do kill -INT "$p" 2>/dev/null || true; done; sleep 2; for p in "${pids[@]}"; do kill -TERM "$p" 2>/dev/null || true; done; sleep 1; for p in "${pids[@]}"; do kill -KILL "$p" 2>/dev/null || true; done; }
trap cleanup EXIT INT TERM
common=(--ros-args -r __ns:=/basalt -p "calibration_file:=$CAL" -p "vio_config_file:=$CFG" -p use_sim_time:=true)
/home/user/nomad_ws/install/basalt_ros/lib/basalt_ros/vio_frontend_node "${common[@]}" -r __node:=vio_frontend -r left_image:=/oak/left/image_rect -r right_image:=/oak/right/image_rect > "$out/frontend.log" 2>&1 & pids+=($!)
/home/user/nomad_ws/install/basalt_ros/lib/basalt_ros/vio_backend_node "${common[@]}" -r __node:=vio_backend -r imu:=/oak/imu/data > "$out/backend.log" 2>&1 & pids+=($!)
$W/install/nomad_localization/lib/nomad_localization/fusion_node --ros-args -r __node:=fusion --params-file "$W/src/nomad_localization/config/fusion_independent.yaml" \
  -p use_sim_time:=true -p imu_topic:=/zed/zed_node/imu/data -p vio_health_required:=${VIO_HEALTH:-false} ${FUSION_ARGS:-} > "$out/fusion.log" 2>&1 & pids+=($!)
# 화면 없이 기록만(재생 뒤 fusion_playback_view.py로 봄)
ros2 bag record -o "$out/result_bag" --use-sim-time /basalt/odom /fusion/odometry /fusion/global_odometry /fusion/status /fusion/path /gps/fix /gps/quality /zed/zed_node/imu/mag /zed/zed_node/imu/data /basalt/optical_flow > "$out/record.log" 2>&1 & pids+=($!)
sleep 4
echo "재생 시작 $(date +%T) rate=$rate out=$out"
ros2 bag play "$S/bag" --clock --rate "$rate" --disable-keyboard-controls \
  --topics /oak/left/image_rect /oak/right/image_rect /oak/imu/data ${GPS_TOPICS-/gps/fix /gps/quality} /zed/zed_node/imu/data /zed/zed_node/imu/mag /tf_static > "$out/play.log" 2>&1
sleep 4
echo "재생 끝 $(date +%T). 보기: python3 $W/tools/fusion_playback_view.py $out/result_bag"
