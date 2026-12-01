"""2026-11-14 Jetson에서 재생 결과(outputs.bin)를 작게 줄이기 (읽기만, 새 파일 final.bin 작성).
마지막 navigation_costmap, 마지막 semantic_validation/slope_deg 이미지와 토픽별 개수만 남긴다.
usage: python3 extract_final.py RUNS_DIR   → RUNS_DIR/<run>/final.bin (+ counts.txt)"""
import struct, sys
from pathlib import Path

def records(path):
    with open(path, "rb") as f:
        while True:
            h = f.read(10)
            if len(h) < 10: return
            t, tl = struct.unpack("<qH", h)
            topic = f.read(tl).decode()
            n, = struct.unpack("<I", f.read(4))
            yield t, topic, f.read(n)

for run in sorted(Path(sys.argv[1]).iterdir()):
    src = run / "outputs.bin"
    if not src.exists(): continue
    keep, counts, meta = {}, {}, None
    for t, topic, d in records(src):
        counts[topic] = counts.get(topic, 0) + 1
        if topic == "#meta": meta = (t, topic, d)
        elif topic.endswith("/navigation_costmap") or topic.endswith("/semantic_validation/slope_deg"):
            keep[topic] = (t, topic, d)
    with open(run / "final.bin", "wb") as f:
        for t, topic, d in ([meta] if meta else []) + list(keep.values()):
            tb = topic.encode(); f.write(struct.pack("<qH", t, len(tb)) + tb + struct.pack("<I", len(d)) + d)
    (run / "counts.txt").write_text("".join(f"{k} {v}\n" for k, v in sorted(counts.items())))
    print(run.name, (run / "final.bin").stat().st_size)
