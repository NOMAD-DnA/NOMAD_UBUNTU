#!/usr/bin/env bash
# 2026-11-14 센서 원본 녹화 시작 (Jetson SSD, rosbag2 humble sqlite3, 120초마다 파일 분할, 무압축).
# 사용: bash record.sh <장면이름>     예) bash record.sh 강의실전체
# 결과: /mnt/ssd/bags/<날짜_시각>_<장면>/  ├ bag/ (db3 조각 + metadata.yaml)  ├ calib/ (보정·설정 사본)  └ record.log
# 끝내기: bash stop_record.sh   (반드시 SIGINT로 끝내야 metadata.yaml이 생김)
set -eo pipefail
SSD=/mnt/ssd
WS=/mnt/ssd/ws/rosbag2_ws
fail() { printf 'RECORD_FAILED: %s\n' "$*" >&2; exit 1; }
scene=${1:-}
[[ -n "$scene" && "$scene" != */* ]] || fail '장면 이름을 주세요 (예: bash record.sh 강의실전체)'
findmnt -n "$SSD" >/dev/null || fail "SSD가 $SSD 에 없음"
[[ -f "$SSD/bags/RECORDING" ]] && fail "이미 녹화 중: $(cat "$SSD/bags/RECORDING")"
free_gb=$(df -BG --output=avail "$SSD" | tail -1 | tr -dc 0-9); (( free_gb >= 30 )) || fail "SSD 남은 공간 ${free_gb}GB (30GB 이상 필요)"
year=$(date -u +%Y); (( year >= 2026 )) || fail "시계가 ${year}년"
[[ -f "$WS/install/setup.bash" ]] || fail "rosbag2 미설치: $WS"
for p in oak_publisher ydlidar_ros2_driver_node; do pgrep -f "/$p( |$)" >/dev/null || fail "센서가 안 켜져 있음: $p (start_sensors.sh 먼저)"; done
pgrep -f zed_camera.preview.launch.py >/dev/null || fail '센서가 안 켜져 있음: ZED'

ws=/home/nvidia/nomad_ws
root="$ws/tools/visual_trial_20261106"
prefix="$root/runtime-map-preview"
session="$SSD/bags/$(TZ=Asia/Seoul date +%Y%m%d_%H%M%S)_$scene"
mkdir -p "$session/calib" "$session/ros_log"

# 노트북에서 VIO·매퍼를 다시 돌릴 때 필요한 보정·설정 사본.
sensor_run=$(cat "$SSD/experiments/sensor_runs/LATEST" 2>/dev/null || true)
for f in "$root/config/oak_basalt_calib.json" "$root/config/factory_eeprom.json" "$root/config/ade20k.preview.json" \
         "$prefix/share/nomad_costmap_cpp/config/oak_g2b_selected_20261030.json" "$prefix/share/nomad_costmap_cpp/config/semantic.real.json" \
         "$prefix/share/nomad_costmap_cpp/config/slope.json" "$prefix/share/nomad_costmap_cpp/config/g2b.yaml" \
         "$ws/config/oak_cpp.yaml" "$ws/config/oak_fastdds_wired.xml" "${sensor_run:+$sensor_run/zed_preview.yaml}"; do
  [[ -n "$f" && -f "$f" ]] && cp -p -- "$f" "$session/calib/"
done
{ echo "scene=$scene"; echo "start_utc=$(date -u +%FT%TZ)"; echo "sensor_run=$sensor_run"; echo "host=$(hostname)";
  echo "rosbag2=$(head -1 "$WS/source_versions.txt" 2>/dev/null)"; } > "$session/info.txt"

TOPICS=(
  /oak/left/image_rect /oak/right/image_rect /oak/imu/data /oak/publish_rates
  /oak/color/image/compressed /oak/device_depth/image_rect /oak/device_depth/camera_info
  /oak/depth/points /oak/calibration/factory /oak/cloud/source_status
  /zed/zed_node/left/image_rect_color /zed/zed_node/left/camera_info /nomad_preview/zed/raw_camera_info
  /zed/zed_node/imu/data /zed/zed_node/imu/mag /zed/zed_node/atm_press /zed/zed_node/temperature/imu
  /scan /point_cloud
  /nomad_preview/field12/class_ids /perception/semantic/class_ids
  /tf_static
)
printf '%s\n' "${TOPICS[@]}" > "$session/topics.txt"

set +u
source /opt/ros/humble/install/setup.bash
source "$ws/install/setup.bash"
source "$WS/install/setup.bash"
set -u
export ROS_DOMAIN_ID=59 ROS_LOCALHOST_ONLY=0 RMW_IMPLEMENTATION=rmw_fastrtps_cpp
export FASTRTPS_DEFAULT_PROFILES_FILE="$ws/config/oak_fastdds_wired.xml" RMW_FASTRTPS_USE_QOS_FROM_XML=0
export ROS_LOG_DIR="$session/ros_log" TMPDIR="$SSD/tmp"

# 수신 대기열: rosbag2 소스의 기본값을 10 -> 200으로 고쳐 빌드함(qos.hpp). --qos-profile-overrides-path는
# 이 Jetson에서 pybind11 버전 차이(rclpy v3 / rosbag2_py v4)로 실패하므로 쓰지 않는다.
setsid ros2 bag record -s sqlite3 -o "$session/bag" --max-bag-duration 120 --max-cache-size 209715200 \
  "${TOPICS[@]}" </dev/null > "$session/record.log" 2>&1 &
pid=$!
printf '%s\n' "$pid" > "$session/record.pid"
printf '%s\n' "$session" > "$SSD/bags/RECORDING"
sleep 4
kill -0 "$pid" 2>/dev/null || { rm -f "$SSD/bags/RECORDING"; tail -n 15 "$session/record.log" >&2; fail "녹화기가 바로 종료됨"; }
printf 'RECORDING_STARTED session=%s pid=%s\n' "$session" "$pid"
