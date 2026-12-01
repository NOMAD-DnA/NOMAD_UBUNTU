#!/usr/bin/env bash
# 2026-11-14 센서만 기동 (녹화용). GUI remote/start_jetson.sh의 센서 단계(190~289행)와 같은 명령·같은 DDS 환경.
# 빠진 것: time_agent 검사(Pi5 없이 수동 시계 사용), 매퍼, Pi5 VIO, 플래너 프로파일.
# 로그·run 폴더는 SSD(/mnt/ssd/experiments/sensor_runs)에 둔다. /tmp 포인터는 쓰지 않아 GUI 시험에 영향 없음.
# 사용: bash start_sensors.sh        (환경변수 NOMAD_SEMANTIC_MODEL=b2|indoor, NOMAD_OAK_CLOUD_HZ=1|2|3|5, NOMAD_CLOUD_SOURCE=opencv|device)
set -eo pipefail
exec 2>&1
SSD=/mnt/ssd
fail() { printf 'SENSORS_FAILED: %s\n' "$*" >&2; exit 1; }
[[ "$(id -un)" = nvidia ]] || fail 'Jetson nvidia 계정에서 실행'
findmnt -n "$SSD" >/dev/null || fail "SSD가 $SSD 에 없음 (내장 플래시에 쓰지 않음)"
year=$(date -u +%Y); (( year >= 2026 )) || fail "시계가 ${year}년. 먼저 시계를 맞춘 뒤 센서를 켤 것 (OAK는 시작 시각을 고정함)"

cloud_source=${NOMAD_CLOUD_SOURCE:-opencv}; case "$cloud_source" in opencv|device) ;; *) fail "NOMAD_CLOUD_SOURCE=$cloud_source";; esac
oak_cloud_hz=${NOMAD_OAK_CLOUD_HZ:-1}; case "$oak_cloud_hz" in 1|2|3|5) ;; *) fail "NOMAD_OAK_CLOUD_HZ=$oak_cloud_hz";; esac
semantic_model=${NOMAD_SEMANTIC_MODEL:-b2}; case "$semantic_model" in b2|indoor) ;; *) fail "NOMAD_SEMANTIC_MODEL=$semantic_model";; esac

ws=/home/nvidia/nomad_ws
root="$ws/tools/visual_trial_20261106"
prefix="$root/runtime-map-preview"
launch="$root/launch/zed_camera.preview.launch.py"

# 이미 센서·매퍼가 돌고 있으면 시작하지 않음 (GUI 시험과 겹치지 않게).
for p in oak_publisher ydlidar_ros2_driver_node external_stereo_cloud nomad_external_frame_alias nomad_semantic_id_adapter nomad_runtime_manager nomad_mapper2 nomad_terrain_mapper; do
  pgrep -f "/$p( |$)" >/dev/null && fail "이미 실행 중: $p (먼저 멈출 것)"
done
pgrep -f zed_camera.preview.launch.py >/dev/null && fail '이미 실행 중: ZED launch'

zed_config=${NOMAD_ZED_PREVIEW_YAML:-}
if [[ -z "$zed_config" ]]; then
  shopt -s nullglob; previous=("$ws"/log/visual_trial_*/zed_preview.yaml); shopt -u nullglob
  [[ ${#previous[@]} -eq 0 ]] || zed_config=${previous[${#previous[@]}-1]}
fi
[[ -n "$zed_config" && -f "$zed_config" ]] || fail 'ZED YAML 없음; NOMAD_ZED_PREVIEW_YAML 지정'
port=${NOMAD_LIDAR_PORT:-/dev/serial/by-id/usb-Silicon_Labs_CP2102_USB_to_UART_Bridge_Controller_0001-if00-port0}
[[ -c "$port" && -r "$port" && -w "$port" ]] || fail "라이다 포트 없음: $port"

set +u
source /opt/ros/humble/install/setup.bash
source "$ws/install/setup.bash"
set -u
export ROS_DOMAIN_ID=59 ROS_LOCALHOST_ONLY=0 RMW_IMPLEMENTATION=rmw_fastrtps_cpp
export FASTRTPS_DEFAULT_PROFILES_FILE="$ws/config/oak_fastdds_wired.xml" RMW_FASTRTPS_USE_QOS_FROM_XML=0
export LD_LIBRARY_PATH="$prefix/lib:/opt/ros/humble/install/lib${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}"
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1

run="$SSD/experiments/sensor_runs/$(TZ=Asia/Seoul date +%Y%m%d_%H%M%S)"
mkdir -p "$run/ros" "$run/oak/ros"
cp -- "$zed_config" "$run/zed_preview.yaml"
sed -i -E '/^[[:space:]]*pub_frame_rate[[:space:]]*:/ s/:[[:space:]]*[^[:space:]#]+/: 3.3333333333/' "$run/zed_preview.yaml"
printf '%s\n' "$zed_config" > "$run/zed_preview_source"
printf '%s\n' "$run" > "$SSD/experiments/sensor_runs/LATEST"

start_module() {
  local name=$1; shift
  setsid env ROS_LOG_DIR="$run/ros" "$@" </dev/null > "$run/$name.log" 2>&1 &
  printf '%s\n' "$!" > "$run/$name.pid"
}
alive() { kill -0 "$(cat "$run/$1.pid")" 2>/dev/null; }
check() { alive "$1" || { tail -n 6 "$run/$1.log" >&2; fail "$1 종료됨 (로그 $run/$1.log)"; }; echo "$1 RUNNING pid=$(cat "$run/$1.pid")"; }

setsid env ROS_LOG_DIR="$run/oak/ros" bash "$ws/scripts/run_oak_cpp.sh" \
  -p enable_device_depth:=true -p device_depth_output_hz:="$oak_cloud_hz.0" \
  -p enable_color_jpeg:=true -p color_fps:=10.0 -p color_jpeg_quality:=80 \
  -p rectified_calibration_json:="$root/config/oak_basalt_calib.json" \
  -p factory_calibration_json:="$root/config/factory_eeprom.json" </dev/null > "$run/oak.log" 2>&1 &
printf '%s\n' "$!" > "$run/oak.pid"
start_module zed bash -c '
  source /home/nvidia/nomad_ws/tools/runtime/module_env.bash
  nomad_run zed ros2 launch /home/nvidia/nomad_ws/tools/visual_trial_20261106/launch/zed_camera.preview.launch.py \
    camera_model:=zed2 camera_name:=zed node_name:=zed_node \
    publish_tf:=false publish_map_tf:=false ros_params_override_path:="$1"
' zed-preview "$run/zed_preview.yaml"
start_module lidar env AMENT_PREFIX_PATH="$prefix:/opt/ros/humble/install" \
  "$prefix/lib/ydlidar_ros2_driver/ydlidar_ros2_driver_node" \
  --ros-args --params-file "$prefix/share/nomad_costmap_cpp/config/g2b.yaml" -p "port:=$port"
for tick in $(seq 1 30); do
  sleep 0.5
  for n in oak zed lidar; do alive "$n" || check "$n"; done
  if (( tick >= 6 )) && grep -q 'OAK: rectified' "$run/oak.log" 2>/dev/null && grep -q 'Lidar has started' "$run/lidar.log" 2>/dev/null; then break; fi
done
for n in oak zed lidar; do check "$n"; done

if [[ "$semantic_model" == indoor ]]; then start_module semantic bash "$ws/semantic.sh" --indoor -p rate_hz:=1.0
else start_module semantic bash "$ws/semantic.sh" -p rate_hz:=1.0; fi
start_module frame_alias "$root/build_external_frame_alias/nomad_external_frame_alias" --ros-args \
  -p confirmed_camera_serial:=23472639 -p same_left_rectified_optical_axis_confirmed:=true \
  -p input_camera_info_topic:=/nomad_preview/zed/raw_camera_info -p output_camera_info_topic:=/zed/zed_node/left/camera_info
if [[ "$semantic_model" == indoor ]]; then start_module semantic_adapter bash "$ws/src/nomad_perception/traversability/run_semantic_adapter.sh"
else start_module semantic_adapter env NOMAD_SEMANTIC_MAPPING="$root/config/ade20k.preview.json" bash "$ws/src/nomad_perception/traversability/run_semantic_adapter.sh"; fi
start_module external_cloud "$root/build_external_cloud/external_stereo_cloud" --ros-args \
  -p factory_json:="$root/config/factory_eeprom.json" -p vio_calib_json:="$root/config/oak_basalt_calib.json" \
  -p output_hz:="$oak_cloud_hz.0" -p initial_source:="$cloud_source"
for tick in $(seq 1 12); do
  sleep 0.5
  for n in semantic frame_alias semantic_adapter external_cloud; do alive "$n" || check "$n"; done
  if (( tick >= 2 )) && grep -q 'Selectable OAK cloud' "$run/external_cloud.log" 2>/dev/null &&
     grep -q 'Verified serial' "$run/frame_alias.log" 2>/dev/null && grep -q 'Verified serial' "$run/semantic_adapter.log" 2>/dev/null; then break; fi
done
for n in semantic frame_alias semantic_adapter external_cloud; do check "$n"; done
printf 'SENSORS_STARTED run=%s semantic=%s cloud=%s@%sHz\n' "$run" "$semantic_model" "$cloud_source" "$oak_cloud_hz"
