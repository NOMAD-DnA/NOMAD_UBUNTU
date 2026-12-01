#!/bin/bash
# Pi5: 지금 융합기의 /fusion/status 핵심값 한 번 읽기(읽기 전용)
run=$(cat /tmp/nomad_integrated_pi_run_dir); pid=$(cat $run/fusion.pid)
source /home/user/nomad_ros.sh >/dev/null 2>&1; source ~/nomad_ws/install/setup.bash
eval "$(tr '\0' '\n' < /proc/$pid/environ | grep -E '^(ROS_DOMAIN_ID|ROS_LOCALHOST_ONLY|FASTRTPS_DEFAULT_PROFILES_FILE|RMW_IMPLEMENTATION|RMW_FASTRTPS_USE_QOS_FROM_XML)=' | sed 's/^/export /')"
echo "fusion pid $pid exe $(readlink -f /proc/$pid/exe) domain $ROS_DOMAIN_ID"
timeout 20 ros2 topic echo --once /fusion/status 2>/dev/null | python3 -c "
import sys,re
t=sys.stdin.read(); keys=['mode','gnss_fusion_mode','vio_failed','vio_failure_reason','vio_epoch','windowxy_aligned','viewer_wxy_pairs','viewer_wxy_fit_sigma_yaw_deg','viewer_wxy_gnss_sigma_m','gps_accepted','rejected_gps']
for k in keys:
  m=re.search(r\"key: \"+k+r\"\n\s*value: '?([^'\n]*)\",t); print(f'  {k} = {m.group(1) if m else \"(없음)\"}')"
timeout 15 ros2 topic echo --once /vio_supervisor/status 2>/dev/null | grep -A1 -E "key: (state|reason|restarts_total)" | grep value | head -3
