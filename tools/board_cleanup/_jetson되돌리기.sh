#!/usr/bin/env bash
# Jetson에서 실행되는 부분(노트북이 ssh로 보냄). 인자: jetson <check | unlink 이름... | apply>
# 2026-11-14 restore_to_emmc.sh와 같은 일(링크 ~/<이름> -> /mnt/ssd/nomad/<이름> 을 플래시로 복사 후 실제 폴더로 교체)을
# 더 엄격하게 합니다: 실제 디스크 사용량(블록)으로 공간 계산 + 1 GB 여유, rsync 실패 확인, 파일 수·링크 수·바이트가
# SSD 원본과 같을 때만 링크 교체, 하나라도 다르면 그 자리에서 멈춤(링크는 그대로). 원본 restore_to_emmc.sh는 고치지 않음.
mode=$2
findmnt -n /mnt/ssd >/dev/null || { echo "  !! SSD(/mnt/ssd)가 없습니다. 중단"; exit 5; }
H=/home/nvidia; SSDN=/mnt/ssd/nomad; MARGIN=$((1024*1024*1024))
hb() { numfmt --to=iec "$1"; }
stat_of() { ( cd "$1" && printf '%s %s %s' "$(find . -type f | wc -l)" "$(find . -type l | wc -l)" "$(find . -type f -printf '%s\n' | awk '{s+=$1}END{print s+0}')" ); }
links() { for l in "$H"/*; do [[ -L "$l" && "$(readlink "$l")" == "$SSDN/"* ]] && echo "$l"; done; }

if [[ $mode == check ]]; then
  need=0; any=0
  for l in $(links); do
    t=$(readlink "$l"); s=$(du -sB1 -- "$t" 2>/dev/null | cut -f1); s=${s:-0}; need=$((need + s)); any=1
    printf '  되돌릴 것  %8s  ~/%s -> %s\n' "$(hb "$s")" "$(basename "$l")" "$t"
  done
  (( any )) || echo "  되돌릴 링크가 없습니다(이미 되돌렸거나 이사 전)."
  for l in "$H"/* "$H"/.[!.]*; do
    [[ -L "$l" ]] || continue; t=$(readlink "$l")
    [[ "$t" == /mnt/ssd/* && "$t" != "$SSDN/"* ]] && echo "  !! 되돌리지 않는 SSD 링크: ~/$(basename "$l") -> $t (SSD를 빼면 끊어짐)"
    [[ "$t" == "$SSDN/"*/* ]] && echo "  !! ~/$(basename "$l") 은 SSD 폴더 안쪽을 가리켜 되돌리기 대상이 아님 -> $t"
  done
  # 홈 링크가 없는 /mnt/ssd/nomad 항목 = SSD에만 있고 되돌리지 않는 것
  for e in "$SSDN"/*; do
    n=$(basename "$e"); [[ -L "$H/$n" && "$(readlink "$H/$n")" == "$e" ]] && continue
    case "$n" in restore_to_emmc.sh|*.sha256) continue;; esac
    printf '  SSD에만 남음 %7s  %s\n' "$(du -sh -- "$e" 2>/dev/null | cut -f1)" "$e"
  done
  for d in bags replay experiments; do
    [[ -d /mnt/ssd/$d ]] && printf '  SSD에만 남음 %7s  /mnt/ssd/%s (녹화·재생 결과)\n' "$(du -sh /mnt/ssd/$d 2>/dev/null | cut -f1)" "$d"
  done
  echo "  !! SSD를 빼면 GUI에서 못 쓰게 되는 것(GUI 스크립트가 /mnt/ssd 경로를 직접 씀, 고치려면 별도 GUI 수정):"
  [[ -d $SSDN/nomad_mapper3_ws ]] && echo "     - 시험 설정의 '새 매퍼3 v3' (nomad_mapper3_ws)"
  [[ -d $SSDN/segformer_indoor5_20261124 || -d $SSDN/indoor_mapper_20261124 ]] && echo "     - 실내 모드·실내 표시 (segformer_indoor5_20261124, indoor_mapper_20261124)"
  echo "     - 시험 종료 때 라이다 모터 끄기 (stop_trial.sh가 ~/nomad_ws/log 가 SSD에 있을 때만 실행)"
  echo "     - GUI '센서 녹화' (/mnt/ssd/bags 에 녹화)"
  free=$(df -B1 --output=avail / | tail -1)
  echo "  ── 필요(실제 디스크 사용량) $(hb $need) + 여유 1 GB  /  플래시 남은 공간 $(hb $free)"
  if (( need + MARGIN < free )); then echo "  ── 공간 충분: 되돌릴 수 있습니다."; exit 0
  else echo "  ── 공간 부족: 되돌릴 수 없습니다. 시험 데이터 삭제(2번)나 '되돌리지 않을 폴더' 지정이 필요합니다."; exit 8; fi
fi

if [[ $mode == unlink ]]; then
  shift 2
  for n in "$@"; do
    [[ "$n" =~ ^[A-Za-z0-9._-]+$ && "$n" != .* ]] || { echo "  !! 이름이 올바르지 않아 건너뜀: $n"; continue; }
    l="$H/$n"; t=$(readlink "$l" 2>/dev/null || true)
    [[ -L "$l" && "$t" == "$SSDN/"* ]] || { echo "  !! $n: SSD 작업폴더 링크가 아니라 건너뜀"; continue; }
    rm -- "$l" && echo "  링크만 지움: ~/$n (SSD 안 $t 는 그대로)" && echo "$(date '+%F %T') ~/$n -> $t" >> "$H/되돌리지않은_SSD링크.txt"
  done
  exit 0
fi

if [[ $mode == apply ]]; then
  need=0; for l in $(links); do s=$(du -sB1 -- "$(readlink "$l")" | cut -f1); need=$((need + s)); done
  free=$(df -B1 --output=avail / | tail -1)
  (( need + MARGIN < free )) || { echo "  !! 공간 부족(필요 $(hb $need)+1 GB, 남음 $(hb $free)). 아무것도 바꾸지 않았습니다."; exit 8; }
  for l in $(links); do
    n=$(basename "$l"); t=$(readlink "$l"); tmp="$l.restoring"
    rm -rf --one-file-system -- "$tmp"          # 이전에 멈춘 우리 복사본이 있으면 새로
    if [[ -d "$t" ]]; then
      rsync -aHAX -- "$t/" "$tmp/"; rc=$?
      a=$(stat_of "$t"); b=$( [[ -d "$tmp" ]] && stat_of "$tmp" )
    else
      cp -p -- "$t" "$tmp"; rc=$?
      cmp -s -- "$t" "$tmp" && a=same b=same || { a=src; b=diff; }
    fi
    if (( rc != 0 )) || [[ "$a" != "$b" ]]; then
      echo "  !! $n 복사 실패(rc=$rc, SSD[$a] 플래시[$b]). 여기서 멈춥니다. ~/$n 은 여전히 SSD 링크입니다."
      rm -rf --one-file-system -- "$tmp"; exit 7
    fi
    rm -- "$l" && mv -- "$tmp" "$l" || { echo "  !! $n 링크 교체 실패. 확인 필요: $l, $tmp"; exit 7; }
    echo "  되돌림 $n  [파일 링크 바이트]=$a"
  done
  left=0
  for l in "$H"/* "$H"/.[!.]*; do [[ -L "$l" && "$(readlink "$l")" == /mnt/ssd/* ]] && { left=1; echo "  !! 아직 SSD 링크: ~/$(basename "$l") -> $(readlink "$l")"; }; done
  df -h / | awk 'NR==2{print "  내장 저장공간 /: 사용 "$3" ("$5"), 남음 "$4}'
  (( left )) && exit 9
  echo "  SSD를 가리키는 링크 없음. SSD 안 원본은 그대로 남아 있습니다."
  exit 0
fi
exit 3
