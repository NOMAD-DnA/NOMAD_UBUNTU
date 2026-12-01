#!/usr/bin/env python3
"""휴대폰 영상 + VIO·융합 궤적(위에서 본 그림) + OAK 카메라 작은 화면 + 속도·융합 상태 띠 종합 영상 (노트북 시각화 전용).
레이아웃은 야지 종합 영상(compose.py)과 같은 1920×1080, 실시간 1배속.
사용: python3 compose_vio_video.py <녹화 폴더> <make_replay_html 결과.html> <휴대폰 mp4> <휴대폰 시작 epoch 초> <출력 mp4> "<제목>" "<부제>" [미리보기 초]
  - 휴대폰 시작 epoch: 휴대폰 영상 첫 프레임의 실제 시각(초). 녹화(bag) 시각과 같은 시계로 맞춘 값.
  - 미리보기 초를 주면 그 시각(녹화 기준 초) 한 장만 PNG로 저장하고 끝.
"""
import sys, json, re, math, subprocess, io
import numpy as np, rosbag2_py
from PIL import Image, ImageDraw, ImageFont
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message

rec, html, phone, phone_t0, out, title, sub = sys.argv[1:8]
phone_t0 = float(phone_t0); preview = float(sys.argv[8]) if len(sys.argv) > 8 else None
FONT = '/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc'; FONTB = '/usr/share/fonts/opentype/noto/NotoSansCJK-Bold.ttc'
fnt = lambda s, b=False: ImageFont.truetype(FONTB if b else FONT, s)
BG = (21, 24, 28); PAN = (30, 34, 40); FG = (233, 237, 241); MUT = (154, 165, 177); GRN = (46, 190, 90); RED = (255, 70, 60); PUR = (170, 90, 230); GRY = (120, 126, 134); DRK = (70, 74, 80); BLU = (63, 140, 230)
W, H, HDR = 1920, 1080, 70; VW, VH = 1152, 648; MW, MH = W - VW, H - HDR; FPS = 10

D = json.loads(re.search(r'const D=(\{.*?\});\n', open(html, encoding='utf-8').read(), re.S).group(1))
N = lambda a: np.array([np.nan if x is None else x for x in a], float)
T0 = D['t0']
vt, vx, vy = N(D['v']['t']), N(D['v']['x']), N(D['v']['y'])
ft, fx, fy = N(D['f']['t']), N(D['f']['x']), N(D['f']['y'])
gt = N(D['g']['t']); used = np.array(D['g']['used'], bool); sol = np.array(D['g']['sol'])
TEND = float(max(vt[-1], gt[-1]))
# 속도(VIO, 1 s 차분)
tt = np.arange(0, TEND, 0.5)
px, py = np.interp(tt, vt, vx), np.interp(tt, vt, vy)
spd = np.r_[0, np.hypot(np.diff(px), np.diff(py)) / 0.5]; spd = np.convolve(spd, np.ones(3) / 3, 'same')
# 융합 상태: 0 정렬 전, 1 GNSS 사용, 2 GNSS 거름(VIO만), 3 GNSS 없음
st = np.zeros(len(gt), int)
for i, t in enumerate(gt):
    st[i] = 3 if sol[i] == 1 else 0 if (not len(ft) or t < ft[0]) else 1 if used[i] else 2
STN = [('정렬 전 (VIO만)', BLU), ('GNSS 사용', PUR), ('GNSS 거름 → VIO만', GRY), ('GNSS 없음 → VIO만', DRK)]
def state_at(t):
    j = np.searchsorted(gt, t) - 1
    return st[max(0, min(j, len(st) - 1))]

# OAK 컬러 영상 (작은 화면)
print('OAK 영상 읽는 중')
r = rosbag2_py.SequentialReader(); r.open(rosbag2_py.StorageOptions(uri=rec + '/bag', storage_id='sqlite3'), rosbag2_py.ConverterOptions('cdr', 'cdr'))
ty = {x.name: x.type for x in r.get_all_topics_and_types()}; r.set_filter(rosbag2_py.StorageFilter(topics=['/oak/color/image/compressed']))
IM = []
while r.has_next():
    tp, d, _ = r.read_next(); m = deserialize_message(d, get_message(ty[tp]))
    IM.append((m.header.stamp.sec + m.header.stamp.nanosec * 1e-9 - T0, bytes(m.data)))
IM.sort(key=lambda x: x[0]); imt = np.array([x[0] for x in IM]); print('OAK', len(IM))

# 오른쪽 궤적 그림 좌표 (북쪽 위)
MAPTOP, MAPBOT = HDR + 110, H - 120
allx, ally = np.r_[vx, fx], np.r_[vy, fy]; allx, ally = allx[np.isfinite(allx)], ally[np.isfinite(ally)]
cx, cy = (allx.min() + allx.max()) / 2, (ally.min() + ally.max()) / 2
SC = min((MW - 60) / (allx.max() - allx.min() + 6), (MAPBOT - MAPTOP - 20) / (ally.max() - ally.min() + 6))
mcx, mcy = VW + MW / 2, (MAPTOP + MAPBOT) / 2
S = lambda x, y: (mcx + (x - cx) * SC, mcy - (y - cy) * SC)
base = Image.new('RGBA', (W, H), BG + (255,)); bd = ImageDraw.Draw(base)
bd.rectangle([0, HDR, VW, HDR + VH], fill=(0, 0, 0, 0))  # 휴대폰 영상 자리(투명)
bd.text((24, 4), title, font=fnt(30, True), fill=FG); bd.text((24, 44), sub, font=fnt(17), fill=MUT)
bd.rectangle([VW, HDR, W, H], fill=PAN)
bd.text((VW + 20, HDR + 14), '위에서 본 궤적 (위 = 북쪽, 격자 10 m)', font=fnt(26, True), fill=FG)
x0, x1 = cx - (MW / 2) / SC, cx + (MW / 2) / SC; y0, y1 = cy - (MAPBOT - mcy) / SC, cy + (mcy - MAPTOP) / SC
for gx in np.arange(math.floor(x0 / 10) * 10, x1, 10):
    a = S(gx, 0)[0]
    if VW < a < W: bd.line([(a, MAPTOP), (a, MAPBOT)], fill=(48, 53, 60), width=1)
for gy in np.arange(math.floor(y0 / 10) * 10, y1, 10):
    b = S(0, gy)[1]
    if MAPTOP < b < MAPBOT: bd.line([(VW, b), (W, b)], fill=(48, 53, 60), width=1)
pts = lambda X, Y: [S(a, b) for a, b in zip(X, Y) if np.isfinite(a) and np.isfinite(b)]
bd.line(pts(vx, vy), fill=(110, 50, 48), width=2); bd.line(pts(fx, fy), fill=(40, 90, 55), width=3)
LY = H - 100
for k, (lab, col) in enumerate([('VIO (로봇 위치 ▲)', RED), ('GNSS 융합 (로봇 위치 ▲)', GRN)]):
    x = VW + 24 + k * 330; bd.rectangle([x, LY + 8, x + 26, LY + 26], fill=col); bd.text((x + 36, LY + 2), lab, font=fnt(22), fill=FG)
bd.text((VW + 24, LY + 44), '흐린 선 = 전체 경로 · 진한 선 = 지금까지 · VIO는 융합 첫 출력 후 60초에 한 번 맞춰 그림', font=fnt(16), fill=MUT)
# 아래 속도 그래프 + 융합 상태 띠
GX0, GX1, GY0, GY1 = 70, VW - 30, HDR + VH + 70, H - 70
bd.text((20, HDR + VH + 12), '앞뒤 속도(m/s) · 띠: 위치 보정 상태', font=fnt(20), fill=MUT)
for k, (lab, col) in enumerate(STN):
    x = 390 + k * 190; bd.rectangle([x, HDR + VH + 18, x + 16, HDR + VH + 34], fill=col); bd.text((x + 22, HDR + VH + 12), lab, font=fnt(17), fill=FG)
TX = lambda t: GX0 + (GX1 - GX0) * t / TEND
smax = max(1.0, float(np.nanpercentile(spd, 99)))
SY = lambda v: GY1 - 30 - (GY1 - 30 - GY0) * v / smax
bd.line([(GX0, SY(0)), (GX1, SY(0))], fill=(60, 66, 74)); bd.text((20, SY(smax) - 12), f'{smax:.1f}', font=fnt(16), fill=MUT); bd.text((20, SY(0) - 12), '0', font=fnt(16), fill=MUT)
bd.line([(TX(a), SY(b)) for a, b in zip(tt, spd)], fill=FG, width=2)
for i in range(len(gt) - 1):
    bd.rectangle([TX(gt[i]), GY1 - 22, TX(gt[i + 1]) + 1, GY1 - 4], fill=STN[st[i]][1])
for s in range(0, int(TEND) + 1, 60):
    bd.text((TX(s) - 10, GY1 + 2), f'{s // 60}분', font=fnt(15), fill=MUT)

def frame(t):
    im = base.copy(); d = ImageDraw.Draw(im)
    # 지나온 길
    m = vt <= t; d.line(pts(vx[m], vy[m]), fill=RED, width=3)
    m = ft <= t
    if m.sum() > 1: d.line(pts(fx[m], fy[m]), fill=GRN, width=5)
    def robot(T, X, Y, col, lab, dx=14):
        if not len(T) or t < T[0]: return
        p = (np.interp(t, T, X), np.interp(t, T, Y)); q = (np.interp(t - 1, T, X), np.interp(t - 1, T, Y))
        hx, hy = p[0] - q[0], p[1] - q[1]; sx, sy = S(*p)
        if math.hypot(hx, hy) > 0.05:
            ang = math.atan2(hy, hx); L = 24
            tri = [(sx + L * math.cos(ang), sy - L * math.sin(ang)), (sx + 12 * math.cos(ang + 2.4), sy - 12 * math.sin(ang + 2.4)), (sx + 12 * math.cos(ang - 2.4), sy - 12 * math.sin(ang - 2.4))]
            d.polygon(tri, fill=col, outline=(255, 255, 255))
        else:
            d.ellipse([sx - 10, sy - 10, sx + 10, sy + 10], fill=col, outline=(255, 255, 255))
        d.text((sx + dx, sy - 30), lab, font=fnt(18, True), fill=col, stroke_width=3, stroke_fill=(0, 0, 0))
    robot(ft, fx, fy, GRN, '융합')
    robot(vt, vx, vy, RED, 'VIO', dx=-56)
    k = state_at(t); lab, col = STN[k]
    w = d.textlength(lab, font=fnt(22, True)) + 30
    d.rounded_rectangle([VW + 20, HDR + 56, VW + 20 + w, HDR + 96], 8, fill=col); d.text((VW + 35, HDR + 60), lab, font=fnt(22, True), fill=(255, 255, 255))
    # 아래 커서·글자
    d.line([(TX(t), GY0 - 6), (TX(t), GY1)], fill=(255, 255, 255), width=2)
    v = float(np.interp(t, tt, spd)); clock = T0 + t + 9 * 3600
    d.text((VW - 470, HDR + VH + 40), f'{int(clock // 3600 % 24):02d}:{int(clock // 60 % 60):02d}:{int(clock % 60):02d}  ·  {t:5.1f}초  ·  속도 {v:.2f} m/s', font=fnt(20, True), fill=FG)
    # OAK 작은 화면
    j = int(np.clip(np.searchsorted(imt, t), 0, len(IM) - 1))
    try:
        oak = Image.open(io.BytesIO(IM[j][1])).convert('RGB'); oak = oak.resize((420, int(420 * oak.height / oak.width)))
        ox, oy = VW - oak.width - 16, HDR + 16
        d.rectangle([ox - 3, oy - 3, ox + oak.width + 3, oy + oak.height + 3], fill=(240, 240, 240)); im.paste(oak, (ox, oy))
        d.text((ox + 8, oy + oak.height - 30), '로봇 OAK 카메라', font=fnt(18, True), fill=(255, 255, 255), stroke_width=2, stroke_fill=(0, 0, 0))
    except Exception:
        pass
    d.text((16, HDR + 10), '휴대폰 영상 (뒤따라 찍음)', font=fnt(22, True), fill=(255, 255, 255), stroke_width=2, stroke_fill=(0, 0, 0))
    return im

if preview is not None:
    fr = frame(preview).convert('RGB'); bgv = subprocess.run(['ffmpeg', '-v', 'error', '-ss', str(max(0, T0 + preview - phone_t0)), '-i', phone, '-frames:v', '1', '-vf', f'scale={VW}:{VH}:force_original_aspect_ratio=increase,crop={VW}:{VH}', '-f', 'rawvideo', '-pix_fmt', 'rgb24', '-'], capture_output=True).stdout
    full = Image.new('RGB', (W, H));
    if len(bgv) == VW * VH * 3: full.paste(Image.frombytes('RGB', (VW, VH), bgv), (0, HDR))
    f2 = frame(preview); full.paste(f2, (0, 0), f2); full.save(out); print('preview', out); sys.exit()

# 영상 구간: 녹화 0 s ~ 끝, 휴대폰 영상은 (T0 + t − phone_t0) 위치
off = T0 - phone_t0  # 녹화 0 s일 때 휴대폰 영상 위치(초). 음수면 휴대폰이 늦게 시작
t_start = max(0.0, -off); t_end = TEND
print(f'휴대폰 오프셋 {off:.2f} s, 출력 {t_start:.1f}~{t_end:.1f} s')
cmd = ['ffmpeg', '-y', '-v', 'error', '-ss', f'{t_start + off:.3f}', '-t', f'{t_end - t_start:.3f}', '-i', phone,
       '-f', 'rawvideo', '-pix_fmt', 'rgba', '-s', f'{W}x{H}', '-r', str(FPS), '-i', '-',
       '-filter_complex', f'[0:v]scale={VW}:{VH}:force_original_aspect_ratio=increase,crop={VW}:{VH},fps=30,pad={W}:{H}:0:{HDR}:black,setpts=PTS-STARTPTS[bg];[1:v]setpts=PTS-STARTPTS[ov];[bg][ov]overlay=eof_action=repeat:format=auto[v]',
       '-map', '[v]', '-c:v', 'libx264', '-preset', 'veryfast', '-crf', '22', '-pix_fmt', 'yuv420p', '-movflags', '+faststart', out]
p = subprocess.Popen(cmd, stdin=subprocess.PIPE)
n = int((t_end - t_start) * FPS)
for k in range(n):
    p.stdin.write(frame(t_start + k / FPS).tobytes())
    if k % 600 == 0: print(f'{k}/{n}', flush=True)
p.stdin.close(); p.wait(); print('done', out, p.returncode)
