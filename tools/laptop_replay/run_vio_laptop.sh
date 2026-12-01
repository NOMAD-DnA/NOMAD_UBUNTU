#!/usr/bin/env bash
# 2026-11-14 노트북에서 녹화 bag으로 로봇 VIO(Basalt, Pi5와 같은 인자) 재현 — A안(빌드 없음).
# 사용: bash run_vio_laptop.sh <세션폴더> [bag 폴더 이름] [재생 배속]
#   예: bash run_vio_laptop.sh 녹화/20261114_171015_수업공간_주행1 bag_trim_35-100s 1.0
# 결과: <세션>/vio_A_<시각>/ (odom bag, 노드 로그, 실행 정보)
set -eo pipefail
here=$(cd "$(dirname "$0")" && pwd)
session=$(cd "${1:?세션 폴더}" && pwd)
bagname=${2:-bag_trim_35-100s}
rate=${3:-1.0}
BAG="$session/$bagname"
CAL="$session/calib/oak_basalt_calib.json"
CFG="/home/user/nomad_laptop_test_ws/configs/basalt_vio_config.json"
for f in "$BAG/metadata.yaml" "$CAL" "$CFG"; do [[ -f "$f" ]] || { echo "없음: $f"; exit 1; }; done
out="$session/vio_A_$(date +%Y%m%d_%H%M%S)"
mkdir -p "$out"
set +u
source /opt/ros/jazzy/setup.bash
source /home/user/nomad_ws/install/setup.bash
set -u
export ROS_DOMAIN_ID=77 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST ROS_LOG_DIR="$out/ros_log"
{ echo "bag=$BAG"; echo "rate=$rate"; echo "calib=$CAL"; echo "config=$CFG"; echo "basalt=$(readlink -f /home/user/nomad_ws/install/basalt_ros/lib/basalt_ros/vio_backend_node) $(stat -c %y /home/user/nomad_ws/install/basalt_ros/lib/basalt_ros/vio_backend_node)"; echo "start=$(date -Is)"; } > "$out/info.txt"

common=(--ros-args -r __ns:=/basalt -p "calibration_file:=$CAL" -p "vio_config_file:=$CFG" -p use_sim_time:=true)
pids=()
cleanup() { for p in "${pids[@]}"; do kill -INT "$p" 2>/dev/null || true; done; sleep 2; for p in "${pids[@]}"; do kill -TERM "$p" 2>/dev/null || true; done; }
trap cleanup EXIT
ros2 run basalt_ros vio_frontend_node "${common[@]}" -r __node:=vio_frontend \
  -r left_image:=/oak/left/image_rect -r right_image:=/oak/right/image_rect > "$out/frontend.log" 2>&1 &
pids+=($!)
ros2 run basalt_ros vio_backend_node "${common[@]}" -r __node:=vio_backend -r imu:=/oak/imu/data > "$out/backend.log" 2>&1 &
pids+=($!)
for i in $(seq 1 30); do sleep 0.5; grep -qi "calib" "$out/backend.log" 2>/dev/null && grep -qi "calib" "$out/frontend.log" 2>/dev/null && break; done
ros2 bag record -o "$out/odom_bag" --use-sim-time /basalt/odom /tf > "$out/record.log" 2>&1 &
rec=$!; pids+=($rec)
sleep 3
echo "재생 시작 $(date +%T) rate=$rate"
ros2 bag play "$BAG" --clock --rate "$rate" --disable-keyboard-controls \
  --topics /oak/left/image_rect /oak/right/image_rect /oak/imu/data > "$out/play.log" 2>&1
echo "재생 끝 $(date +%T)"
sleep 4
kill -INT "$rec"; for i in $(seq 1 20); do kill -0 "$rec" 2>/dev/null || break; sleep 0.5; done
echo "end=$(date -Is)" >> "$out/info.txt"
echo "OUT=$out"
