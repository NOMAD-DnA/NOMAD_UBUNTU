#!/usr/bin/env bash
# NOMAD 보드 정리 스크립트 공통 부분 (2026-11-26). 직접 실행하지 않고 다른 스크립트가 불러 씁니다.
# 보드 주소: GUI가 마지막에 쓴 주소(~/.local/state/nomad-trial/boards.json)를 기본으로 쓰고,
#            PI5= JETSON= PI4= 로 바꿀 수 있습니다.  예) JETSON=nvidia@<JETSON_IP> bash 1_보드데이터_미리보기.sh
# 접속: 노트북 키(~/.ssh/nomad_operator_ed25519)를 먼저 쓰고, 안 되면 비밀번호를 직접 입력합니다.
#       호스트 키는 GUI와 같은 known_hosts로 확인하며, 모르는 보드에는 접속하지 않습니다.

STATE="${XDG_STATE_HOME:-$HOME/.local/state}/nomad-trial"
_saved() { python3 -c 'import json,sys
try: print(json.load(open(sys.argv[1])).get(sys.argv[2], ""))
except Exception: print("")' "$STATE/boards.json" "$1"; }
PI5="${PI5:-$(_saved pi)}"
JETSON="${JETSON:-$(_saved jetson)}"
PI4="${PI4:-$(_saved pi4)}"

SSH_OPTS=(-o ConnectTimeout=6 -o ServerAliveInterval=5 -o ServerAliveCountMax=6
          -o StrictHostKeyChecking=yes -o "UserKnownHostsFile=$STATE/known_hosts $HOME/.ssh/known_hosts"
          -o LogLevel=ERROR)
[[ -f "$HOME/.ssh/nomad_operator_ed25519" ]] && SSH_OPTS+=(-i "$HOME/.ssh/nomad_operator_ed25519")

host_of() { case "$1" in pi5) echo "$PI5";; jetson) echo "$JETSON";; pi4) echo "$PI4";; esac; }
name_of() { case "$1" in pi5) echo "Pi5";; jetson) echo "Jetson";; pi4) echo "Pi4";; esac; }

# 보드에서 스크립트 실행: run_remote <역할> <원격 스크립트 내용> [인자...]
run_remote() {
  local role=$1 body=$2; shift 2
  local host; host=$(host_of "$role")
  [[ -n "$host" ]] || { echo "  !! $(name_of "$role") 주소가 없습니다. 예: $(echo "$role" | tr a-z A-Z)=user@주소 bash $0"; return 2; }
  # 인자는 보드 셸에서 다시 해석되지 않도록 %q로 감싸 보냄
  ssh "${SSH_OPTS[@]}" "$host" "bash -s -- $(printf '%q ' "$@")" <<<"$body"
}

# 원격 공통 머리: 계정·보드 표식 확인, 시험 진행 중이면 거부 (역할은 $1)
REMOTE_HEAD=$(cat <<'EOF'
set -uo pipefail
role=$1
case $role in
  pi5)    want=user;   mark="$HOME/nomad_ws/install/nomad_front_recorder";;
  jetson) want=nvidia; mark="/home/nvidia/nomad_ws";;
  pi4)    want=user;   mark="$HOME/nomad_cpp_ws";;
  *) echo "  !! 알 수 없는 역할"; exit 3;;
esac
[[ "$(id -un)" == "$want" && -e "$mark" ]] || { echo "  !! $(hostname)/$(id -un): 이 보드는 $role 이 아닌 것 같습니다($mark 없음). 중단"; exit 3; }
[[ $role == pi4 && -e "$HOME/nomad_ws/install/nomad_front_recorder" ]] && { echo "  !! 전방 녹화기가 설치된 Pi5로 보입니다. 중단"; exit 3; }
echo "  보드: $(hostname) ($(id -un)), 시계 $(TZ=Asia/Seoul date '+%m-%d %H:%M')"
busy=$(pgrep -af '/nomad_[A-Za-z0-9_]*ws/install/|ros2 bag record|front_recorder|basalt|planner_node|colcon' 2>/dev/null | grep -v -e pgrep -e 'bash -s' || true)
[[ $role == jetson && -f /mnt/ssd/bags/RECORDING ]] && busy="$busy
센서 녹화 중: $(cat /mnt/ssd/bags/RECORDING)"
if [[ -n "${busy//[$'\n ']/}" ]]; then
  echo "  !! 시험·녹화·빌드가 실행 중이라 중단합니다(GUI에서 시험 종료 후 다시):"
  printf '%s\n' "$busy" | sed 's/^/     /' | head -8
  exit 4
fi
EOF
)
