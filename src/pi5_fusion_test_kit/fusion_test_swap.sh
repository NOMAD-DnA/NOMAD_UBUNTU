#!/usr/bin/env bash
# Pi5에서 실행: GUI가 띄운 융합기를 window_xy 시험판으로 바꾸거나(on) 원래대로 되돌린다(off). status = 지금 상태.
# 바꿀 때 원래 프로세스의 인자·환경(도메인, DDS 프로필, 로그 폴더, 설정 파일)을 그대로 쓰고
# 바이너리와 gnss_fusion_mode만 바꾼다. fusion.pid를 갱신하므로 GUI의 시험 정지가 그대로 동작한다.
set -euo pipefail
mode=${1:?on|off|status}
run=$(cat /tmp/nomad_integrated_pi_run_dir 2>/dev/null || true)
[ -n "$run" ] && [ -f "$run/fusion.pid" ] || { echo "실행 중인 시험이 없습니다(/tmp/nomad_integrated_pi_run_dir)."; exit 2; }
pid=$(cat "$run/fusion.pid"); test_bin=$HOME/nomad_fusion_test_ws/install/nomad_localization/lib/nomad_localization/fusion_node
orig_bin=$HOME/nomad_ws/install/nomad_localization/lib/nomad_localization/fusion_node
cur=$(readlink -f /proc/$pid/exe 2>/dev/null || true)
if [ "$mode" = status ]; then echo "fusion pid $pid exe $cur"; [ "$cur" = "$(readlink -f $test_bin)" ] && echo "→ 시험판(window_xy)" || echo "→ 원래 융합기"; exit 0; fi
if [ -n "$cur" ]; then
  mapfile -d '' argv < /proc/$pid/cmdline
  mapfile -d '' envv < /proc/$pid/environ
elif [ -f "$run/fusion_orig.cmdline" ]; then
  # 융합기가 꺼져 있으면 처음에 저장한 원래 인자·환경으로 다시 띄운다.
  echo "융합기(pid $pid)가 꺼져 있어 저장된 원래 인자·환경을 씁니다."
  mapfile -d '' argv < "$run/fusion_orig.cmdline"; mapfile -d '' envv < "$run/fusion_orig.environ"
else echo "fusion pid $pid가 없고 저장된 인자도 없습니다."; exit 2; fi
if [ "$mode" = on ]; then
  [ -n "$cur" ] && [ "$cur" = "$(readlink -f $test_bin)" ] && { echo "이미 시험판"; exit 0; }
  [ -x "$test_bin" ] || { echo "시험판이 빌드되지 않았습니다: $test_bin"; exit 2; }
  if [ -n "$cur" ] && [ "$cur" != "$(readlink -f $test_bin)" ]; then
    printf '%s\0' "${argv[@]}" > "$run/fusion_orig.cmdline"; printf '%s\0' "${envv[@]}" > "$run/fusion_orig.environ"; fi
  newbin=$test_bin; extra=(-p gnss_fusion_mode:=window_xy -p vio_health_required:=true); log=$run/fusion_test.log
  setup="source /home/user/nomad_ros.sh; source $HOME/nomad_ws/install/setup.bash; source $HOME/nomad_fusion_test_ws/install/setup.bash"
elif [ "$mode" = off ]; then
  [ -f "$run/fusion_orig.cmdline" ] || { echo "되돌릴 원래 인자가 없습니다"; exit 2; }
  mapfile -d '' argv < "$run/fusion_orig.cmdline"; mapfile -d '' envv < "$run/fusion_orig.environ"
  newbin=$orig_bin; extra=(); log=$run/fusion.log
  setup="source /home/user/nomad_ros.sh; source $HOME/nomad_ws/install/setup.bash"
else echo "on|off|status"; exit 2; fi
# 이전 융합기 정지(그룹 → 단일 순서), 잠금 해제 대기
if kill -0 $pid 2>/dev/null; then pg=$(ps -o pgid= -p $pid | tr -d ' '); kill -INT -- -"$pg" 2>/dev/null || kill -INT $pid; fi
for i in $(seq 1 20); do kill -0 $pid 2>/dev/null || break; sleep .25; done
kill -0 $pid 2>/dev/null && kill -TERM $pid; sleep .5
args=("${argv[@]:1}" "${extra[@]}")
# 2026-11-17: nomad_ros.sh가 ROS_DOMAIN_ID 등을 덮어쓰므로, 원래 프로세스의 통신 설정을 source 뒤에 다시 지정한다.
keep=""
for kv in "${envv[@]}"; do
  case "$kv" in ROS_DOMAIN_ID=*|ROS_LOCALHOST_ONLY=*|FASTRTPS_DEFAULT_PROFILES_FILE=*|RMW_IMPLEMENTATION=*|RMW_FASTRTPS_USE_QOS_FROM_XML=*|ROS_LOG_DIR=*|ROS_AUTOMATIC_DISCOVERY_RANGE=*)
    keep+=" export $(printf '%q' "$kv");";; esac
done
setup="$setup;${keep%;}"
quoted=$(printf ' %q' "$newbin" "${args[@]}")
setsid env -i "${envv[@]}" bash -c "$setup; exec$quoted" </dev/null >> "$log" 2>&1 &
echo $! > "$run/fusion.pid"; sleep 2
echo "융합기 교체: $mode, 새 pid $(cat $run/fusion.pid), 로그 $log"; readlink -f /proc/$(cat $run/fusion.pid)/exe || echo "경고: 새 융합기가 바로 종료됨 — 로그 확인"
