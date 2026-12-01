#!/usr/bin/env bash
# 3. Jetson 작업 폴더를 SSD → 내장 플래시로 되돌리기 전 확인 (읽기만, 아무것도 바꾸지 않음)
# 보여 주는 것: 되돌릴 링크와 크기, SSD에만 남는 것(새 매퍼3·녹화), 필요 용량 vs 플래시 남은 공간.
# 사용: bash 3_Jetson_되돌리기_미리보기.sh      (주소 바꾸기: JETSON=nvidia@주소 bash ...)
here=$(cd "$(dirname "$0")" && pwd); source "$here/공통.sh"
echo "■ Jetson  ($JETSON)"
run_remote jetson "$REMOTE_HEAD
$(cat "$here/_jetson되돌리기.sh")" jetson check || echo "  (확인 못 함)"
