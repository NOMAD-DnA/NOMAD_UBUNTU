#!/usr/bin/env bash
# 2026-11-14 녹화·센서 상태 한 번 보기 (읽기만): 녹화 크기와 증가 속도, SSD·플래시 남은 공간, CPU·온도, 센서 프로세스.
SSD=/mnt/ssd
s=$(cat "$SSD/bags/RECORDING" 2>/dev/null)
if [[ -n "$s" ]]; then
  a=$(du -sb "$s/bag" 2>/dev/null | cut -f1); sleep 5; b=$(du -sb "$s/bag" 2>/dev/null | cut -f1)
  echo "녹화 중: $s"
  echo "  크기 $(numfmt --to=iec ${b:-0})  증가 $(numfmt --to=iec $(( (${b:-0}-${a:-0})/5 )))/s  조각 $(ls "$s/bag"/*.db3 2>/dev/null | wc -l)개"
  kill -0 "$(cat "$s/record.pid")" 2>/dev/null && echo "  녹화기 살아 있음" || echo "  !! 녹화기 죽음"
else echo "녹화 중 아님"; fi
echo "SSD 남음 $(df -h --output=avail $SSD | tail -1 | tr -d ' ')  플래시 남음 $(df -h --output=avail / | tail -1 | tr -d ' ')"
for p in oak_publisher ydlidar_ros2_driver_node external_stereo_cloud nomad_external_frame_alias segformer; do pgrep -f "$p" >/dev/null && echo "  $p OK" || echo "  $p 없음"; done
pgrep -f zed_camera.preview.launch.py >/dev/null && echo "  zed OK" || echo "  zed 없음"
timeout 2 tegrastats --interval 1000 2>/dev/null | head -1 | grep -oE "CPU \[[^]]*\]|[A-Za-z]+@[0-9.]+C" | head -4 | paste -sd' '
uptime | sed 's/.*load/load/'
