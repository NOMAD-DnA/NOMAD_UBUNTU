#!/usr/bin/env bash
# 보드에서 실행되는 부분(노트북이 ssh로 보냄). 인자: <역할> list  또는  <역할> delete <목록표식>
# 지우는 것 = 시험할 때마다 새로 생기는 폴더만:
#   Pi5    ~/nomad_ws/log/visual_trial_* (전방 영상 front_video 포함), ~/nomad_ws/log/record_gnss_*, ~/.ros/log/*
#   Jetson ~/nomad_ws/log/visual_trial_*, ~/nomad_planning_ws/log/planning_jetson_*, ~/.ros/log/*
#          단, zed_preview.yaml이 든 가장 최근 visual_trial_* 하나는 남김
#          (GUI 시작 스크립트 start_jetson.sh가 ZED 설정을 이전 시험 폴더에서만 가져오기 때문)
#   Pi4    ~/nomad_cpp_ws/log/planning_output_*, ~/nomad_ws/log/visual_trial_*, ~/.ros/log/*
# 남기는 것: 코드·빌드·설정, 설치 백업(log/의 다른 폴더), 메모 front_video_notes.json, Jetson SSD의 bags·replay·experiments.
# delete는 list 때 보여 준 목록과 지금 목록이 같을 때만 지움(목록표식 비교).
mode=$2; want_sig=${3:-}
case $role in
  pi5)    pats=("nomad_ws/log/visual_trial_*" "nomad_ws/log/record_gnss_*" ".ros/log/*");;
  jetson) pats=("nomad_ws/log/visual_trial_*" "nomad_planning_ws/log/planning_jetson_*" ".ros/log/*");;
  pi4)    pats=("nomad_cpp_ws/log/planning_output_*" "nomad_ws/log/visual_trial_*" ".ros/log/*");;
esac
cd "$HOME" || exit 3
shopt -s nullglob
keep_zed=""
if [[ $role == jetson ]]; then
  for f in $(ls -1dt nomad_ws/log/visual_trial_*/ 2>/dev/null); do
    [[ -f "${f}zed_preview.yaml" ]] && { keep_zed=${f%/}; break; }
  done
fi
items=(); sizes=(); total=0
for p in "${pats[@]}"; do
  for f in $p; do
    [[ "$f" == "$keep_zed" ]] && continue
    real=$(realpath -e -- "$f" 2>/dev/null) || continue
    case "$real/" in "$HOME"/*|/mnt/ssd/nomad/*) ;; *) echo "  건너뜀(홈·SSD 작업폴더 밖): $f -> $real"; continue;; esac
    s=$(du -sb -- "$f" 2>/dev/null | cut -f1); s=${s:-0}
    items+=("$f"); sizes+=("$s"); total=$((total + s))
  done
done
sig=$(printf '%s\n' "${items[@]}" | sha1sum | cut -c1-12)

if [[ $mode == list ]]; then
  for i in "${!items[@]}"; do printf '  지울 것  %8s  ~/%s\n' "$(numfmt --to=iec "${sizes[$i]}")" "${items[$i]}"; done
  [[ -n "$keep_zed" ]] && printf '  남김     %8s  ~/%s  ← ZED 설정(zed_preview.yaml) 원본, 다음 GUI 시작에 필요\n' "$(du -sh -- "$keep_zed" | cut -f1)" "$keep_zed"
  for d in $(printf '%s\n' "${pats[@]}" | xargs -n1 dirname | sort -u); do
    [[ -d "$d" && "$d" != .ros/log ]] || continue
    for e in "$d"/* "$d"/.[!.]*; do
      [[ "$e" == "$keep_zed" ]] && continue
      keep=1; for i in "${items[@]}"; do [[ "$i" == "$e" ]] && keep=0 && break; done
      (( keep )) && printf '  남김     %8s  ~/%s\n' "$(du -sh -- "$e" 2>/dev/null | cut -f1)" "$e"
    done
  done | head -40
  echo "  ── 지울 것 ${#items[@]}개, 합계 $(numfmt --to=iec $total)   (목록표식 $sig)"
  df -h / | awk 'NR==2{print "  내장 저장공간 /: 전체 "$2", 사용 "$3" ("$5"), 남음 "$4}'
  findmnt -n /mnt/ssd >/dev/null 2>&1 && df -h /mnt/ssd | awk 'NR==2{print "  SSD /mnt/ssd: 사용 "$3" ("$5"), 남음 "$4}'
  exit 0
fi

[[ $mode == delete ]] || exit 3
[[ -n "$want_sig" && "$want_sig" == "$sig" ]] || { echo "  !! 미리보기 뒤에 목록이 바뀌어 지우지 않았습니다. 다시 실행하세요."; exit 6; }
(( ${#items[@]} )) || { echo "  지울 것이 없습니다."; exit 0; }
n=0
for f in "${items[@]}"; do
  rm -rf --one-file-system -- "$f" && n=$((n + 1)) || echo "  !! 못 지움: ~/$f"
done
echo "  ── ${n}/${#items[@]}개 삭제, 약 $(numfmt --to=iec $total) 비움"
df -h / | awk 'NR==2{print "  내장 저장공간 /: 사용 "$3" ("$5"), 남음 "$4}'
(( n == ${#items[@]} ))
