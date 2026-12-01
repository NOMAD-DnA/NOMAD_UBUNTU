#!/usr/bin/env bash
# 4. Jetson 작업 폴더를 SSD → 내장 플래시로 되돌리기 (실제 실행)
# 순서: 미리보기 → (선택) 되돌리지 않을 폴더는 링크만 지움 → 다시 미리보기 → '되돌리기' 입력 → 실행 → 확인
# 먼저 2_보드데이터_삭제.sh jetson 으로 시험 데이터를 지우면 필요한 공간이 줄어듭니다.
# 폴더마다 SSD 원본과 파일 수·링크 수·바이트가 같을 때만 바꾸고, 다르면 멈춥니다. SSD 안 원본은 지우지 않습니다.
# 끝난 뒤 SSD 빼기: GUI 시험 한 번 확인 → ssh -t (Jetson) sudo poweroff (비밀번호는 직접) → 전원 분리 → SSD 제거
here=$(cd "$(dirname "$0")" && pwd); source "$here/공통.sh"
body="$REMOTE_HEAD
$(cat "$here/_jetson되돌리기.sh")"
echo "■ Jetson  ($JETSON)"
run_remote jetson "$body" jetson check; rc=$?
(( rc == 0 || rc == 8 )) || { echo "  확인 못 해서 중단합니다."; exit 1; }
echo
echo "  되돌리지 않을 폴더가 있으면 이름을 띄어 써서 입력하세요(예: nomad_replay_20261113)."
echo "  그 폴더는 홈의 링크만 지우고 SSD 안 내용은 그대로 둡니다(SSD를 빼면 Jetson에서는 없어짐). 없으면 그냥 Enter."
read -r -p "  > " skip
if [[ -n "${skip// /}" ]]; then
  read -r -a names <<<"$skip"
  for n in "${names[@]}"; do [[ "$n" =~ ^[A-Za-z0-9._-]+$ ]] || { echo "  이름에 쓸 수 없는 글자가 있습니다: $n (중단)"; exit 1; }; done
  read -r -p "  ${names[*]} 의 링크를 지우려면 y: " yn
  [[ "$yn" == y ]] && run_remote jetson "$body" jetson unlink "${names[@]}"
  echo; run_remote jetson "$body" jetson check; rc=$?
fi
(( rc == 0 )) || { echo "  공간이 부족하거나 확인이 안 돼 여기서 멈춥니다. 바뀐 것은 위에서 링크만 지운 폴더뿐입니다."; exit 1; }
echo
read -r -p "  실제로 되돌리려면 되돌리기 라고 입력: " ans
[[ "$ans" == 되돌리기 ]] || { echo "  취소했습니다."; exit 0; }
run_remote jetson "$body" jetson apply
rc=$?
echo
if (( rc == 0 )); then
  echo "  끝. 다음 순서:"
  echo "   1) GUI로 시험 한 번 켜서 정상 동작 확인 (위 '못 쓰게 되는 것' 목록은 제외)"
  echo "   2) 노트북에서: ssh -t $JETSON sudo poweroff   (Jetson 비밀번호 직접 입력)"
  echo "   3) 전원 분리 → SSD 제거 → 전원 연결"
else
  echo "  !! 되돌리기가 끝나지 않았습니다(rc=$rc). 위 메시지를 확인하세요. SSD를 빼지 마세요."
fi
