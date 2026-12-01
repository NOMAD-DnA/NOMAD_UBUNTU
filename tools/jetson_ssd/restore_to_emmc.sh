#!/usr/bin/env bash
# 2026-11-14 프로젝트 종료 때(SSD를 빼기 전에) /mnt/ssd/nomad/ 의 작업 폴더를 내장 플래시로 되돌린다.
# 각 링크(~/<이름> -> /mnt/ssd/nomad/<이름>): 플래시 공간 확인 → 플래시로 복사 → 비교 → 링크를 실제 폴더로 교체.
# 미리보기(기본): bash restore_to_emmc.sh      실제: bash restore_to_emmc.sh --apply
# 녹화 bag·재생 결과(/mnt/ssd/bags, replay, experiments)는 되돌리지 않는다(노트북 등으로 따로 옮길 것).
set -euo pipefail
APPLY=0; [[ "${1:-}" == --apply ]] && APPLY=1
SSD=/mnt/ssd; DEST=$SSD/nomad; H=/home/nvidia
say(){ echo "[$(date +%H:%M:%S)] $*"; }
findmnt -n "$SSD" >/dev/null || { echo "SSD 없음"; exit 1; }
links=(); need=0
for l in "$H"/*; do
  [[ -L "$l" ]] || continue; t=$(readlink "$l"); [[ "$t" == "$DEST/"* ]] || continue
  links+=("$l"); s=$(du -sb "$t" | cut -f1); need=$((need+s)); say "대상 $(basename "$l")  $(numfmt --to=iec $s)"
done
free=$(df -B1 --output=avail / | tail -1)
say "필요 $(numfmt --to=iec $need) / 플래시 남은 공간 $(numfmt --to=iec $free)"
(( need < free - 500*1024*1024 )) || { echo "중단: 플래시 공간 부족(500 MB 여유 유지). 큰 폴더(nomad_replay 등)를 빼거나 플래시를 정리할 것"; exit 1; }
[[ $APPLY == 1 ]] || { say "미리보기만 했습니다. 실제로 하려면 --apply"; exit 0; }
for l in "${links[@]}"; do
  t=$(readlink "$l"); tmp="$l.restoring"
  rsync -aHAX "$t/" "$tmp/" 2>/dev/null || { [[ -f "$t" ]] && cp -p "$t" "$tmp"; }
  rm "$l"; mv "$tmp" "$l"; say "되돌림 $(basename "$l")"
done
say "끝. 이제 SSD를 빼도 됩니다(먼저 sudo poweroff). /etc/fstab의 <SSD_LABEL> 줄은 nofail이라 남겨도 부팅됨."
