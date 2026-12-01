#!/usr/bin/env bash
# 2026-11-14 녹화 끝내기: 녹화기 프로세스 그룹에 SIGINT → metadata.yaml 생성 대기(최대 60초) → 없으면 reindex.
set -uo pipefail
SSD=/mnt/ssd
WS=/mnt/ssd/ws/rosbag2_ws
session=$(cat "$SSD/bags/RECORDING" 2>/dev/null) || { echo "녹화 중이 아님"; exit 1; }
pid=$(cat "$session/record.pid")
kill -INT -- "-$pid" 2>/dev/null || kill -INT "$pid" 2>/dev/null
for i in $(seq 1 120); do kill -0 "$pid" 2>/dev/null || break; sleep 0.5; done
kill -0 "$pid" 2>/dev/null && { echo "60초 안에 안 끝나서 SIGTERM"; kill -TERM -- "-$pid" 2>/dev/null || kill -TERM "$pid"; sleep 2; }
rm -f "$SSD/bags/RECORDING"
echo "end_utc=$(date -u +%FT%TZ)" >> "$session/info.txt"
set +u; source /opt/ros/humble/install/setup.bash; source "$WS/install/setup.bash"; set -u
if [[ ! -f "$session/bag/metadata.yaml" ]]; then
  echo "metadata.yaml 없음 → reindex"; ros2 bag reindex "$session/bag" sqlite3 >> "$session/record.log" 2>&1 || true
fi
ros2 bag info "$session/bag" | tee "$session/bag_info.txt"
du -sh "$session"
echo "RECORDING_STOPPED session=$session"
