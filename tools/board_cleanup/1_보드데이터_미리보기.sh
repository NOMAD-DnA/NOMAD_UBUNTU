#!/usr/bin/env bash
# 1. 보드 시험 데이터 미리보기 (읽기만, 아무것도 지우지 않음)
# 사용: bash 1_보드데이터_미리보기.sh            → Pi5·Jetson·Pi4 모두
#       bash 1_보드데이터_미리보기.sh jetson     → 고른 보드만 (pi5 / jetson / pi4)
here=$(cd "$(dirname "$0")" && pwd); source "$here/공통.sh"
roles=("$@"); (( ${#roles[@]} )) || roles=(pi5 jetson pi4)
body="$REMOTE_HEAD
$(cat "$here/_보드데이터.sh")"
for r in "${roles[@]}"; do
  echo "■ $(name_of "$r")  ($(host_of "$r"))"
  run_remote "$r" "$body" "$r" list || echo "  (확인 못 함: 꺼져 있거나 주소가 바뀜. 주소를 바꾸려면 $(echo "$r" | tr a-z A-Z)=계정@주소 를 앞에 붙이세요)"
  echo
done
