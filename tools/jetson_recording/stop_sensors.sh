#!/usr/bin/env bash
# 2026-11-14 start_sensors.sh로 켠 센서만 멈춘다 (LATEST run의 pid 파일 기준, 프로세스 그룹에 SIGINT → 5초 뒤 SIGTERM).
# 녹화 중이면 먼저 stop_record.sh로 녹화를 끝낼 것.
set -uo pipefail
SSD=/mnt/ssd
run=${1:-$(cat "$SSD/experiments/sensor_runs/LATEST" 2>/dev/null)}
[[ -n "$run" && -d "$run" ]] || { echo "센서 run 폴더 없음"; exit 1; }
[[ -f "$SSD/bags/RECORDING" ]] && { echo "녹화 중입니다. 먼저 stop_record.sh"; exit 1; }
pids=()
for f in "$run"/*.pid; do p=$(cat "$f"); kill -0 "$p" 2>/dev/null && pids+=("$p"); done
for p in "${pids[@]}"; do kill -INT -- "-$p" 2>/dev/null || kill -INT "$p" 2>/dev/null; done
for i in $(seq 1 10); do sleep 0.5; left=0; for p in "${pids[@]}"; do kill -0 "$p" 2>/dev/null && left=1; done; [[ $left = 0 ]] && break; done
for p in "${pids[@]}"; do kill -0 "$p" 2>/dev/null && { kill -TERM -- "-$p" 2>/dev/null || kill -TERM "$p"; }; done
sleep 1
remain=$(pgrep -d' ' -f 'oak_publisher|ydlidar_ros2_driver_node|external_stereo_cloud|nomad_external_frame_alias|zed_camera.preview|component_container_isolated' || true)
[[ -z "$remain" ]] && echo "SENSORS_STOPPED run=$run" || echo "남은 프로세스: $remain"
