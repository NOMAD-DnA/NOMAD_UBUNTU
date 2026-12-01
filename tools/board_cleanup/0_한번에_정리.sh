#!/usr/bin/env bash
# 0. 한 번에 정리 (whiptail 화면) — 1~4번을 순서대로: 보드별 시험 데이터 목록 → '삭제' 확인 → 삭제
#    → Jetson 되돌리기 미리보기 → '되돌리기' 확인 → 되돌리기 → SSD 빼는 순서 안내.
# 단계마다 확인합니다. 안전장치(목록표식, 실행 중 거부, 복사 검증)는 1~4번과 같은 부품(_보드데이터.sh, _jetson되돌리기.sh)을 씁니다.
# 화면에 나온 내용은 이 폴더의 기록_날짜시각.txt 에도 남습니다.
# 사용: bash 0_한번에_정리.sh      (주소 바꾸기: JETSON=nvidia@주소 bash 0_한번에_정리.sh)
here=$(cd "$(dirname "$0")" && pwd); source "$here/공통.sh"
command -v whiptail >/dev/null || { echo "whiptail이 없습니다. 1~4번 스크립트를 쓰세요."; exit 1; }
[[ -t 0 && -t 1 ]] || { echo "터미널에서 직접 실행하세요."; exit 1; }

T="NOMAD 보드 정리"
LOG="$here/기록_$(date +%Y%m%d_%H%M%S).txt"
read -r rows cols < <(stty size 2>/dev/null || echo "24 80"); H=$(( rows - 4 )); W=$(( cols - 6 )); (( H > 30 )) && H=30; (( W > 110 )) && W=110
(( H < 15 || W < 60 )) && { echo "터미널 창을 조금 키워 주세요(최소 64x19)."; exit 1; }

log()  { printf '%s\n' "$*" >>"$LOG"; }
show() { whiptail --title "$T — $1" --scrolltext --msgbox "$2" "$H" "$W"; }   # 긴 내용(스크롤)
note() { whiptail --title "$T" --msgbox "$1" 12 "$W"; }
wait_box() { whiptail --title "$T" --infobox "$1" 8 "$W"; }
ask_word() {  # ask_word <질문> <정답단어> → 맞으면 0
  local a; a=$(whiptail --title "$T" --inputbox "$1" 11 "$W" 3>&1 1>&2 2>&3) || return 1
  [[ "$a" == "$2" ]]
}
remote() {  # remote <역할> <부품파일> <인자...>  → 출력은 $OUT, 결과 코드는 반환값
  local role=$1 part=$2; shift 2
  OUT=$(run_remote "$role" "$REMOTE_HEAD
$(cat "$here/$part")" "$@" 2>&1); local rc=$?
  log "── $(name_of "$role") $* (rc=$rc)"; log "$OUT"; return $rc
}

log "NOMAD 보드 정리 $(date '+%F %T')  Pi5=$PI5 Jetson=$JETSON Pi4=$PI4"

# ── 시작: 할 일 고르기
sel=$(whiptail --title "$T" --checklist \
"보드 주소: Pi5 ${PI5:-없음} · Jetson ${JETSON:-없음} · Pi4 ${PI4:-없음}
할 일을 고르세요(스페이스로 선택, Enter로 시작). 단계마다 다시 확인합니다." 16 "$W" 4 \
  pi5     "Pi5 시험 데이터 삭제"    ON \
  jetson  "Jetson 시험 데이터 삭제" ON \
  pi4     "Pi4 시험 데이터 삭제"    ON \
  restore "Jetson SSD → 내장 플래시 되돌리기" ON 3>&1 1>&2 2>&3) || { echo "취소했습니다."; exit 0; }
sel=${sel//\"/}
declare -A done_msg

# ── 1·2단계: 보드별 목록 → 삭제
for r in pi5 jetson pi4; do
  [[ " $sel " == *" $r "* ]] || continue
  n=$(name_of "$r")
  wait_box "$n ($(host_of "$r")) 에 연결해 목록을 읽는 중…
(비밀번호를 물으면 아래 터미널에 입력)"
  remote "$r" _보드데이터.sh "$r" list; rc=$?
  sig=$(grep -o '목록표식 [0-9a-f]*' <<<"$OUT" | awk '{print $2}')
  if (( rc != 0 )) || [[ -z "$sig" ]]; then
    show "$n 확인 실패" "$n 에 연결하지 못했거나 확인이 안 돼 건너뜁니다(rc=$rc).

$OUT"; done_msg[$r]="건너뜀(연결·확인 실패)"; continue
  fi
  if grep -q '지울 것 0개' <<<"$OUT"; then
    show "$n 목록" "$OUT

지울 것이 없어 넘어갑니다."; done_msg[$r]="지울 것 없음"; continue
  fi
  show "$n 목록 (지울 것 / 남김)" "$OUT

다음 화면에서 '삭제'를 입력해야 지웁니다. 되돌릴 수 없습니다."
  if ask_word "$n 의 '지울 것'을 지우려면  삭제  라고 입력하세요.
(다른 것을 입력하거나 취소하면 건너뜀)" 삭제; then
    wait_box "$n 에서 삭제하는 중…"
    remote "$r" _보드데이터.sh "$r" delete "$sig"; rc=$?
    show "$n 삭제 결과" "$OUT$( ((rc)) && printf '\n\n!! 삭제가 다 끝나지 않았습니다(rc=%s).' "$rc")"
    done_msg[$r]=$( ((rc)) && echo "삭제 일부 실패(rc=$rc)" || grep -o '[0-9]*/[0-9]*개 삭제, 약 [^ ]* 비움' <<<"$OUT")
  else
    done_msg[$r]="건너뜀(삭제 입력 안 함)"
  fi
done

# ── 3·4단계: Jetson 되돌리기
restore_msg="고르지 않음"; restored=0
if [[ " $sel " == *" restore "* ]]; then
  restore_msg="중단"
  while :; do
    wait_box "Jetson ($JETSON) 되돌리기 미리보기를 읽는 중…"
    remote jetson _jetson되돌리기.sh jetson check; rc=$?
    if (( rc != 0 && rc != 8 )); then
      show "Jetson 확인 실패" "확인하지 못해 되돌리기를 멈춥니다(rc=$rc).

$OUT"; restore_msg="확인 실패(rc=$rc)"; break
    fi
    show "Jetson 되돌리기 미리보기" "$OUT"
    if (( rc == 8 )) || whiptail --title "$T" --yesno --defaultno \
        "되돌리지 않을(SSD에만 두고 Jetson에서는 없어지게 할) 폴더가 있습니까?" 9 "$W"; then
      names=$(whiptail --title "$T" --inputbox \
"되돌리지 않을 폴더 이름을 띄어 써서 입력하세요(예: nomad_replay_20261113).
홈의 링크만 지우고 SSD 안 내용은 그대로 둡니다. 비우고 확인하면 그만둡니다." 12 "$W" 3>&1 1>&2 2>&3) || names=""
      if [[ -z "${names// /}" ]]; then
        (( rc == 8 )) && { note "공간이 부족해 되돌리기를 멈춥니다. 바뀐 것은 없습니다."; restore_msg="공간 부족으로 멈춤"; break; }
      else
        read -r -a arr <<<"$names"; bad=""
        for x in "${arr[@]}"; do [[ "$x" =~ ^[A-Za-z0-9._-]+$ ]] || bad="$bad $x"; done
        [[ -n "$bad" ]] && { note "이름에 쓸 수 없는 글자가 있습니다:$bad"; continue; }
        if whiptail --title "$T" --yesno --defaultno "${arr[*]} 의 링크를 지울까요?" 9 "$W"; then
          remote jetson _jetson되돌리기.sh jetson unlink "${arr[@]}"
          show "링크 지운 결과" "$OUT"
        fi
        continue        # 다시 미리보기
      fi
    fi
    if ask_word "SSD → 내장 플래시로 실제로 되돌리려면  되돌리기  라고 입력하세요.
폴더마다 SSD 원본과 같은지 확인 후 바꾸며, 크기에 따라 수 분~수십 분 걸립니다." 되돌리기; then
      wait_box "Jetson 되돌리는 중… 창을 닫지 마세요. (수 분~수십 분)"
      remote jetson _jetson되돌리기.sh jetson apply; rc=$?
      if (( rc == 0 )); then restored=1; restore_msg="완료 (SSD 링크 없음)"
        show "되돌리기 결과" "$OUT"
      else restore_msg="끝나지 않음(rc=$rc) — SSD 빼지 말 것"
        show "되돌리기 결과" "$OUT

!! 되돌리기가 끝나지 않았습니다(rc=$rc). SSD를 빼지 마세요."
      fi
    else
      restore_msg="취소(되돌리기 입력 안 함)"
    fi
    break
  done
fi

# ── 마무리
sum="Pi5     : ${done_msg[pi5]:-고르지 않음}
Jetson  : ${done_msg[jetson]:-고르지 않음}
Pi4     : ${done_msg[pi4]:-고르지 않음}
되돌리기: $restore_msg
"
(( restored )) && sum+="
SSD 빼는 순서:
 1) GUI로 시험 한 번 켜서 정상 동작 확인
    (새 매퍼3·실내 모드·라이다 모터 끄기·센서 녹화는 SSD가 없으면 안 됨)
 2) 노트북 터미널에서: ssh -t $JETSON sudo poweroff   (비밀번호 직접 입력)
 3) 전원 분리 → SSD 제거 → 전원 연결
"
sum+="
기록: $LOG"
log "── 요약"; log "$sum"
show "요약" "$sum"
clear; printf '%s\n' "$sum"
