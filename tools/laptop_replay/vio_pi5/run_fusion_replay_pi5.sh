#!/usr/bin/env bash
# 2026-11-16 노트북 전용: Pi5 VIO 구성(health 판 Basalt + vio_supervisor 자동 재시작) + 융합기(window_xy 사본) 녹화 재생. 보드 접속 없음.
# 사용: bash run_fusion_replay_pi5.sh <녹화 세션> <보정 json> [배속] ; 환경: FUSION_ARGS(기본 window_xy), OUT_TAG
set -eo pipefail
S=$(cd "${1:?녹화 세션}" && pwd); export NOMAD_VIO_CAL=$(readlink -f "${2:?보정 json}"); rate=${3:-1.0}
P=/home/user/nomad_laptop_test_ws/forks/vio_pi5_ws; F=/home/user/nomad_laptop_test_ws/forks/gnss_windowxy_ws
out="$S/fusion_replay_$(date +%Y%m%d_%H%M%S)${OUT_TAG:-_pi5}"
if pgrep -f "^/[^ ]*(basalt_ros/vio_frontend_node|basalt_ros/vio_backend_node|nomad_localization/fusion_node|vio_supervisor)( |$)" >/dev/null; then echo "남은 노드가 있어 중단"; exit 2; fi
mkdir -p "$out/locks"; echo "$out" > "$out/pointer"
{ echo "calib=$NOMAD_VIO_CAL"; echo "start_offset=${START_OFFSET:-0}"; echo "fusion_args=${FUSION_ARGS:--p gnss_fusion_mode:=window_xy}"; echo "basalt=$P (Pi5 11-11 health판 사본)"; } > "$out/info.txt"
set +u; source /opt/ros/jazzy/setup.bash; source /home/user/nomad_ws/install/setup.bash; source $P/install/setup.bash; source $F/install/setup.bash; set -u
export ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-88} ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST ROS_LOG_DIR="$out/ros"
B=$P/tools/run_basalt_laptop.sh
rec=
pids=()
stop_vio() { local p; p=$(cat "$out/vio.pid" 2>/dev/null || true); [ -n "$p" ] && for s in INT TERM KILL; do kill -$s -- -"$p" 2>/dev/null || true; sleep 1.5; done; }
cleanup() { kill -INT "$rec" 2>/dev/null || true; for i in $(seq 1 40); do kill -0 "$rec" 2>/dev/null || break; sleep 0.5; done; for p in "${pids[@]}"; do kill -INT "$p" 2>/dev/null || true; done; sleep 2; stop_vio; for p in "${pids[@]}"; do kill -KILL "$p" 2>/dev/null || true; done; }
trap cleanup EXIT INT TERM
setsid /bin/bash "$B" > "$out/vio.log" 2>&1 < /dev/null & echo $! > "$out/vio.pid"
$F/install/nomad_localization/lib/nomad_localization/fusion_node --ros-args -r __node:=fusion --params-file "$F/src/nomad_localization/config/fusion_independent.yaml" \
  -p use_sim_time:=true -p imu_topic:=/zed/zed_node/imu/data -p vio_health_required:=true ${FUSION_ARGS:--p gnss_fusion_mode:=window_xy} > "$out/fusion.log" 2>&1 & pids+=($!)
$P/install/nomad_vio_supervisor/lib/nomad_vio_supervisor/vio_supervisor --ros-args --params-file $P/src/nomad_vio_supervisor/config/vio_supervisor.yaml \
  -p run_dir:="$out" -p pointer_file:="$out/pointer" -p lock_dir:="$out/locks" -p basalt_script:="$B" -p vio_profile:=$P/tools/empty_fastdds.xml > "$out/supervisor.log" 2>&1 & pids+=($!)
ros2 bag record -o "$out/result_bag" --use-sim-time /basalt/odom /basalt/health /basalt/optical_flow /fusion/odometry /fusion/global_odometry /fusion/status /fusion/vio_epoch /vio_supervisor/status /gps/fix /gps/quality /zed/zed_node/imu/mag /zed/zed_node/imu/data > "$out/record.log" 2>&1 & rec=$!; pids=($rec "${pids[@]}")
sleep 5
echo "재생 시작 $(date +%T) rate=$rate out=$out"
ros2 bag play "$S/bag" --clock --rate "$rate" --disable-keyboard-controls ${START_OFFSET:+--start-offset $START_OFFSET} \
  --topics /oak/left/image_rect /oak/right/image_rect /oak/imu/data /gps/fix /gps/quality /zed/zed_node/imu/data /zed/zed_node/imu/mag /tf_static > "$out/play.log" 2>&1
sleep 4
echo "재생 끝 $(date +%T). 재시작 로그: grep VIO_SUPERVISOR $out/supervisor.log"
