#!/bin/bash
# Runs front_recorder against fake frames in a temporary directory, first raw
# mono (AVI path), then JPEG CompressedImage (passthrough .mjpeg path).
# Uses only localhost and the given ROS_DOMAIN_ID. Never touches the real trial.
set -u
bin=$(cd "$(dirname "$0")" && pwd)
: "${ROS_DOMAIN_ID:?set an isolated ROS_DOMAIN_ID}"
export ROS_LOCALHOST_ONLY=1
code=0
for mode in mono jpeg; do
  echo "=== mode $mode"
  tmp=$(mktemp -d)
  export ROS_LOG_DIR="$tmp/ros"
  mkdir -p "$ROS_LOG_DIR"  # both processes would otherwise race to create it (seen on Pi5)
  if [[ $mode == jpeg ]]; then extra=(-p topic:=/test_front/compressed -p compressed:=true); else extra=(-p topic:=/test_front/image); fi
  "$bin/front_recorder" --ros-args -p run_dir:="$tmp" "${extra[@]}" -p segment_s:=5.0 \
    -p min_free_gb:=0.1 >"$tmp/recorder.log" 2>&1 &
  rec=$!
  "$bin/recorder_scenario" publish "$tmp" "$mode" || code=1
  kill -INT $rec
  for _ in $(seq 30); do kill -0 $rec 2>/dev/null || break; sleep 0.1; done
  if kill -0 $rec 2>/dev/null; then echo "FAIL recorder still running 3 s after SIGINT"; code=1; kill -KILL $rec; fi
  wait $rec 2>/dev/null
  "$bin/recorder_scenario" verify "$tmp" "$mode" || code=1
  if command -v ffmpeg >/dev/null; then
    errors=$(for f in "$tmp"/front_video/seg_*.avi "$tmp"/front_video/seg_*.mjpeg; do [[ -f $f ]] || continue
      if [[ $f == *.mjpeg ]]; then ffmpeg -nostdin -v error -f mjpeg -i "$f" -f null - 2>&1; else ffmpeg -nostdin -v error -i "$f" -f null - 2>&1; fi; done | wc -l)
    if [[ "$errors" == 0 ]]; then echo "PASS 10 ffmpeg decodes every segment without errors"; else echo "FAIL 10 ffmpeg decode errors: $errors"; code=1; fi
  fi
  echo "--- size per frame: $(( $(cat "$tmp"/front_video/seg_* | wc -c) / 120 )) bytes"
  echo "--- recorder log"; grep -E "FRONT_RECORDER|ERROR" "$tmp/recorder.log"
  rm -rf "$tmp"
done
echo "OVERALL $([[ $code == 0 ]] && echo PASS || echo FAIL)"
exit $code
