#!/usr/bin/env bash
# 2026-11-14 NOMAD 작업 폴더를 내장 플래시 → /mnt/ssd/nomad/ 로 이사 (sudo 불필요, nvidia 소유 폴더만).
# 각 폴더: SSD로 복사 → 파일 수·바이트·링크 수 비교 → 원본을 <이름>.moving_20261114 로 이름만 바꿈 → 원래 자리에 SSD 링크.
# 원본 삭제는 하지 않는다(기능 확인 후 별도로). 실행 중인 NOMAD 프로세스가 있으면 거부.
set -euo pipefail
SSD=/mnt/ssd; DEST=$SSD/nomad; H=/home/nvidia; TAG=moving_20261114
DIRS=(nomad_ws nomad_mapper2_ws nomad_terrain_ws nomad_planning_ws nomad_gridmap_ws nomad_replay_20261113
      segformer_woomyeon segformer_runtime models old_work traversability_semantic_stage_20261106_3)
FILES=(jetson_traversability_source_20261106_3.tar.gz jetson_traversability_source_20261106_3.tar.gz.sha256)
say(){ echo "[$(date +%H:%M:%S)] $*"; }
[[ "$(id -un)" = nvidia ]] || { echo "nvidia 계정에서 실행"; exit 1; }
findmnt -n "$SSD" >/dev/null || { echo "SSD 없음"; exit 1; }
busy=$(pgrep -a -f 'oak_publisher|ydlidar|zed_camera|external_stereo|nomad_mapper|nomad_terrain|nomad_runtime|colcon|ros2 bag|planner' | grep -v pgrep || true)
[[ -z "$busy" ]] || { echo "실행 중인 프로세스가 있어 중단:"; echo "$busy"; exit 1; }
mkdir -p "$DEST"
stat_of(){ ( cd "$1" && printf '%s %s %s' "$(find . -type f | wc -l)" "$(find . -type l | wc -l)" "$(find . -type f -printf '%s\n' | awk '{s+=$1}END{print s+0}')" ); }
for d in "${DIRS[@]}"; do
  src=$H/$d
  if [[ -L "$src" ]]; then say "건너뜀(이미 링크): $d -> $(readlink "$src")"; continue; fi
  [[ -d "$src" ]] || { say "없음: $d"; continue; }
  [[ -e "$DEST/$d" ]] && { echo "중단: $DEST/$d 가 이미 있음"; exit 1; }
  say "복사 $d ($(du -sh "$src" | cut -f1))"
  rsync -aHAX "$src/" "$DEST/$d/"
  a=$(stat_of "$src"); b=$(stat_of "$DEST/$d")
  [[ "$a" == "$b" ]] || { echo "중단: 불일치 $d 원본[$a] SSD[$b] (원본 그대로)"; exit 1; }
  mv "$src" "$src.$TAG"
  ln -s "$DEST/$d" "$src"
  say "완료 $d  [파일 링크 바이트]=$a  → $(readlink "$src")"
done
for f in "${FILES[@]}"; do
  src=$H/$f; [[ -f "$src" && ! -L "$src" ]] || continue
  cp -p "$src" "$DEST/$f" && cmp -s "$src" "$DEST/$f" && mv "$src" "$src.$TAG" && ln -s "$DEST/$f" "$src" && say "완료 $f"
done
say "이사 끝. 원본은 ~/*.$TAG 로 남아 있음(플래시 공간은 아직 그대로). 기능 확인 후 삭제."
df -h / "$SSD" | tail -2
