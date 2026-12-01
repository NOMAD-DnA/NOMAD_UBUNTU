#!/usr/bin/env bash
# 2. 보드 시험 데이터 삭제 — 보드마다 목록을 보여 주고, '삭제'를 직접 입력해야 지웁니다. 되돌릴 수 없습니다.
# 사용: bash 2_보드데이터_삭제.sh             → Pi5·Jetson·Pi4 차례로
#       bash 2_보드데이터_삭제.sh pi5         → 고른 보드만
# 시험·녹화가 실행 중인 보드는 거부하고, 보여 준 목록과 달라졌으면 지우지 않습니다. 범위는 _보드데이터.sh 맨 위 설명 참조.
here=$(cd "$(dirname "$0")" && pwd); source "$here/공통.sh"
roles=("$@"); (( ${#roles[@]} )) || roles=(pi5 jetson pi4)
body="$REMOTE_HEAD
$(cat "$here/_보드데이터.sh")"
for r in "${roles[@]}"; do
  echo "■ $(name_of "$r")  ($(host_of "$r"))"
  out=$(run_remote "$r" "$body" "$r" list); rc=$?
  printf '%s\n' "$out"
  sig=$(grep -o '목록표식 [0-9a-f]*' <<<"$out" | awk '{print $2}')
  if (( rc != 0 )) || [[ -z "$sig" ]]; then echo "  건너뜀"; echo; continue; fi
  if grep -q '지울 것 0개' <<<"$out"; then echo "  지울 것이 없어 넘어갑니다."; echo; continue; fi
  read -r -p "  위 '지울 것'을 $(name_of "$r")에서 지우려면 삭제 라고 입력 (그 밖에는 건너뜀): " ans
  if [[ "$ans" == 삭제 ]]; then
    run_remote "$r" "$body" "$r" delete "$sig" || echo "  !! 삭제가 다 끝나지 않았습니다(위 메시지 확인)"
  else
    echo "  건너뜀 (아무것도 지우지 않음)"
  fi
  echo
done
