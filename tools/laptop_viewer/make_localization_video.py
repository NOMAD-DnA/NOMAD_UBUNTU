#!/usr/bin/env python3
# 2026-11-16 노트북 전용(보드 코드 아님): 위치추정 시나리오 결과 영상 만들기.
# 입력: 원본 센서 녹화(OAK 왼쪽 영상) + 융합 재생 결과 bag(/basalt/odom, /basalt/optical_flow, /fusion/*, /gps/fix, ZED 지자계·IMU)
# 사용: python3 make_localization_video.py <녹화 세션 폴더> <result_bag> <출력.mp4> [--title 글] [--from 초 --to 초] [--frame 초 --png 그림]
# 화면(1920×1080): 위 왼쪽 = VIO 특징점 추적 영상, 위 오른쪽 = 궤적(VIO·융합), 아래 = GPS 상태 / 지자계 나침반 / 방향 차이·높이 그래프.
import sys, math, argparse, subprocess, collections, numpy as np, rosbag2_py
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message
from scipy.spatial.transform import Rotation as R
import matplotlib; matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.patches import Circle, FancyArrow, Polygon
from matplotlib.collections import LineCollection
plt.rcParams["font.family"] = "Noto Sans CJK JP"; plt.rcParams["axes.unicode_minus"] = False
FWD = np.array([-0.00453401, -0.02442952, -0.99969127])
BLUE, RED, GREEN, ORANGE, YEL, GRAY, INK, MUTED, LIGHT = "#2a78d6", "#e34948", "#1baf7a", "#eb6834", "#eda100", "#9a9893", "#0b0b0b", "#52514e", "#d6d5d0"
ap = argparse.ArgumentParser(); ap.add_argument("session"); ap.add_argument("bag"); ap.add_argument("out")
ap.add_argument("--title", default="NOMAD 위치추정 시나리오 — VIO + GNSS 융합"); ap.add_argument("--sub", default=""); ap.add_argument("--start-label", default="출발 = 실제 도착(원위치 복귀)")
ap.add_argument("--from", dest="t_from", type=float, default=0); ap.add_argument("--to", type=float, default=1e9)
ap.add_argument("--frame", type=float); ap.add_argument("--png"); a = ap.parse_args()
st = lambda m: m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
def reader(uri, topics):
    r = rosbag2_py.SequentialReader(); r.open(rosbag2_py.StorageOptions(uri=uri, storage_id=""), rosbag2_py.ConverterOptions("cdr", "cdr"))
    ty = {t.name: t.type for t in r.get_all_topics_and_types()}; r.set_filter(rosbag2_py.StorageFilter(topics=[t for t in topics if t in ty]))
    while r.has_next():
        tp, d, _ = r.read_next(); yield tp, deserialize_message(d, get_message(ty[tp]))
# ---------- 결과 bag ----------
M = collections.defaultdict(list)
for tp, m in reader(a.bag, ["/basalt/odom", "/basalt/optical_flow", "/fusion/odometry", "/fusion/global_odometry", "/fusion/status", "/gps/fix", "/zed/zed_node/imu/mag", "/zed/zed_node/imu/data"]): M[tp].append(m)
def odom(L):
    t = np.array([st(m) for m in L]); p = np.array([[m.pose.pose.position.x, m.pose.pose.position.y, m.pose.pose.position.z] for m in L])
    q = np.array([[m.pose.pose.orientation.x, m.pose.pose.orientation.y, m.pose.pose.orientation.z, m.pose.pose.orientation.w] for m in L]); i = np.argsort(t); return t[i], p[i], q[i]
tv, pv, qv = odom(M["/basalt/odom"]); tf, pf, qf = odom(M["/fusion/odometry"])
T0 = tv[0]; tv = tv - T0; tf = tf - T0; TEND = tv[-1]
pv0 = pv[0].copy(); pv = pv - pv0; pf = pf - pv0
def heading(q): f = R.from_quat(q).apply(FWD); return np.degrees(np.unwrap(np.arctan2(f[:, 1], f[:, 0])))
hv = heading(qv); hf = heading(qf); fw = R.from_quat(qv).apply(FWD)
wrap = lambda x: (np.asarray(x) + 180) % 360 - 180
path = np.r_[0, np.cumsum(np.linalg.norm(np.diff(pv[:, :2], axis=0), axis=1))]
# 특징점 (cam0)
FL = {}
for m in M["/basalt/optical_flow"]:
    if m.observations: FL[m.header.stamp.sec * 1000000000 + m.header.stamp.nanosec] = {k.id: (k.affine_transform[4], k.affine_transform[5]) for k in m.observations[0].keypoints}
fl_keys = np.array(sorted(FL)); print("optical_flow 프레임", len(fl_keys))
# 지자계(ZED 자체 중력으로 기울기 보정, 차 앞 기준 북쪽 각)
Lm, Li = M["/zed/zed_node/imu/mag"], M["/zed/zed_node/imu/data"]
tm = np.array([st(m) for m in Lm]) - T0; B = np.array([[m.magnetic_field.x, m.magnetic_field.y, m.magnetic_field.z] for m in Lm])
ti = np.array([st(m) for m in Li]) - T0; acc = np.array([[m.linear_acceleration.x, m.linear_acceleration.y, m.linear_acceleration.z] for m in Li])
accf = np.array([np.convolve(acc[:, j], np.ones(25) / 25, "same") for j in range(3)]).T
up = np.array([np.interp(tm, ti, accf[:, j]) for j in range(3)]).T; up /= np.linalg.norm(up, axis=1)[:, None]
xh = np.array([1.0, 0, 0]) - up[:, [0]] * up; xh /= np.linalg.norm(xh, axis=1)[:, None]; yh = np.cross(up, xh)
mh = B - np.sum(B * up, 1)[:, None] * up; phi = np.degrees(np.arctan2(np.sum(mh * yh, 1), np.sum(mh * xh, 1)))
Bn = 1e6 * np.linalg.norm(B, axis=1); s0 = tm < 5; B0 = Bn[s0].mean(); good = np.abs(Bn / B0 - 1) <= 0.15
phi0 = math.degrees(np.angle(np.mean(np.exp(1j * np.radians(phi[s0]))))); hv0 = np.interp(tm[s0], tv, hv).mean()
phiv = wrap(phi0 - (np.interp(tm, tv, hv) - hv0)); dif = wrap(phi - phiv)
# GPS
gt = np.array([st(m) for m in M["/gps/fix"]]) - T0; gs_ = np.array([m.status.status for m in M["/gps/fix"]])
gsig = np.array([math.sqrt(max(m.position_covariance[0], 0)) if math.isfinite(m.position_covariance[0]) else np.nan for m in M["/gps/fix"]])
gsig[gs_ < 0] = np.nan
# 융합 상태
ts, ST = [], []
for m in M["/fusion/status"]:
    ts.append(st(m) - T0); ST.append({v.key: v.value for s in m.status for v in s.values})
ts = np.array(ts)
def ix(arr, t): return int(max(0, min(len(arr) - 1, np.searchsorted(arr, t, "right") - 1)))
# ---------- 화면 틀 ----------
W, H = 19.2, 10.8
fig = plt.figure(figsize=(W, H), dpi=100, facecolor="white")
fig.text(.012, .972, a.title, fontsize=22, fontweight="bold", color=INK, va="center")
fig.text(.012, .937, a.sub, fontsize=12.5, color=MUTED, va="center")
tClock = fig.text(.988, .955, "", fontsize=18, ha="right", va="center", color=INK, family="Noto Sans CJK JP")
# 위 왼쪽: 카메라
axI = fig.add_axes([.012, .365, .455, .52]); axI.axis("off")
img = axI.imshow(np.zeros((480, 640)), cmap="gray", vmin=0, vmax=255, extent=(0, 640, 480, 0))
trail = LineCollection([], linewidths=1.2); axI.add_collection(trail)
pts = axI.scatter([], [], s=22, edgecolors="black", linewidths=.4)
axI.set_xlim(0, 640); axI.set_ylim(480, 0)
axI.set_title("VIO 카메라(OAK 왼쪽) — Basalt 특징점 추적", fontsize=13, loc="left", color=INK)
tImg = axI.text(8, 470, "", color="white", fontsize=11.5, va="bottom", bbox=dict(fc="black", alpha=.55, ec="none"))
# 위 오른쪽: 궤적
axM = fig.add_axes([.505, .375, .48, .51])
axM.plot(pv[:, 0], pv[:, 1], "-", color="#ecebe8", lw=6, zorder=1)
lV, = axM.plot([], [], "-", color=BLUE, lw=2.4, zorder=3, label="VIO (Basalt, 장착각 +2.49° 보정)")
lF, = axM.plot([], [], "--", color=RED, lw=1.8, zorder=4, label="융합 출력 (VIO + GNSS drift_correction)")
axM.plot(0, 0, "s", color=GREEN, ms=11, zorder=5, label=a.start_label)
axM.legend(loc="center right", fontsize=10.5, frameon=True, framealpha=.9)
xs = np.r_[pv[:, 0], pf[:, 0]]; ys = np.r_[pv[:, 1], pf[:, 1]]; cx, cy = (xs.max() + xs.min()) / 2, (ys.max() + ys.min()) / 2
span = max(xs.max() - xs.min(), (ys.max() - ys.min()) * .48 / .53 * 9 / 16 * 1.9) / 2 + 2
axM.set_aspect("equal", adjustable="datalim"); axM.set_xlim(cx - span * 2.2, cx + span * 2.2); axM.set_ylim(ys.min() - 1.5, ys.max() + 1.5)
axM.grid(alpha=.3); axM.set_xlabel("x (m)"); axM.set_ylabel("y (m)"); axM.set_title("궤적 — 로봇 지도 좌표(출발점 기준)", fontsize=13, loc="left", color=INK)
car = [None]; tMap = axM.text(.01, .99, "", transform=axM.transAxes, va="top", fontsize=11.5, family="Noto Sans CJK JP", bbox=dict(fc="white", alpha=.9, ec=LIGHT))
# 아래 1: GPS
axG = fig.add_axes([.04, .065, .27, .225])
axG.set_title("GNSS 상태 (위치 표준편차 σ, 단독 측위)", fontsize=12.5, loc="left", color=INK)
axG.set_yscale("log"); axG.set_ylim(0.3, 100); axG.set_xlim(0, TEND); axG.grid(alpha=.3, which="both"); axG.set_xlabel("시간 (s)"); axG.set_ylabel("σ (m)")
nofix = gs_ < 0
for k in range(len(gt) - 1):
    if nofix[k]: axG.axvspan(gt[k], gt[k + 1], color="#f6d9d9", lw=0)
axG.axhline(10, color=MUTED, lw=.8, ls=":"); axG.text(2, 11, "σ 10 m (거부 기준 근처)", fontsize=8.5, color=MUTED)
lGs, = axG.plot([], [], ".", color=ORANGE, ms=4); vG = axG.axvline(0, color=INK, lw=1)
axG.text(.99, .04, "붉은 띠 = 위치 없음(NO FIX)", transform=axG.transAxes, ha="right", fontsize=8.5, color="#b33")
tG = axG.text(.01, .97, "", transform=axG.transAxes, va="top", fontsize=10, color=INK, bbox=dict(fc="white", alpha=.9, ec=LIGHT))
# 아래 2: 나침반
axC = fig.add_axes([.335, .035, .2, .27]); axC.set_aspect("equal"); axC.axis("off"); axC.set_xlim(-1.45, 1.45); axC.set_ylim(-1.9, 1.35)
axC.add_patch(Circle((0, 0), 1, fill=False, lw=2, color=MUTED))
for d in range(0, 360, 30):
    c, s = math.cos(math.radians(d)), math.sin(math.radians(d)); axC.plot([.88 * c, c], [.88 * s, s], color=MUTED, lw=1)
axC.add_patch(Polygon([[0, .3], [-.12, -.2], [0, -.11], [.12, -.2]], closed=True, color=MUTED)); axC.text(0, 1.1, "차 앞", ha="center", fontsize=9.5, color=MUTED)
nM, = axC.plot([], [], "-", lw=4.5, solid_capstyle="round"); nV, = axC.plot([], [], "-", lw=2.6, color=BLUE, solid_capstyle="round")
tNM = axC.text(0, 0, "N", fontsize=12, fontweight="bold", ha="center", va="center"); tNV = axC.text(0, 0, "N", fontsize=10, color=BLUE, ha="center", va="center")
fig.text(.435, .305, "지자계 나침반 (ZED, 기울기 보정)", fontsize=12.5, color=INK, ha="center")
tC = axC.text(0, -1.45, "", ha="center", fontsize=10.5, color=INK)
# 아래 3: 방향 차이 + 높이
axD = fig.add_axes([.585, .2, .4, .1]); axZ = fig.add_axes([.585, .055, .4, .1], sharex=axD)
axD.scatter(tm[~good], dif[~good], s=1.5, color=LIGHT); sD = axD.scatter([], [], s=2.5, color=GREEN)
axD.axhline(0, color=MUTED, lw=.8); axD.set_ylim(-180, 180); axD.set_yticks([-180, 0, 180]); axD.set_xlim(0, TEND); axD.grid(alpha=.3)
axD.set_title("지자계 북 − VIO 북 (초록 = 지자계 정상, 회색 = 실내 자기 교란)", fontsize=11, loc="left", color=INK); plt.setp(axD.get_xticklabels(), visible=False)
axZ.plot(tv, pv[:, 2], color="#ecebe8", lw=3); lZ, = axZ.plot([], [], color=BLUE, lw=1.8); axZ.axhline(0, color=MUTED, lw=.8)
axZ.set_ylim(-1.6, 1.2); axZ.grid(alpha=.3); axZ.set_xlabel("시간 (s)"); axZ.set_title("VIO 높이 z (평지면 0 근처가 정상)", fontsize=11, loc="left", color=INK)
vD = axD.axvline(0, color=INK, lw=1); vZ = axZ.axvline(0, color=INK, lw=1)
fig.add_artist(plt.Line2D([.012, .988], [.335, .335], transform=fig.transFigure, color=LIGHT, lw=1.2))
# ---------- 프레임 그리기 ----------
hist = collections.deque(maxlen=12)  # 최근 특징점 위치(궤적 꼬리)
age = collections.Counter()
def draw(t, frame, fl):
    img.set_data(frame)
    if fl is not None:
        for k in list(age):
            if k not in fl: del age[k]
        for k in fl: age[k] += 1
        hist.append(fl)
        segs, cols = [], []
        for k, (x, y) in fl.items():
            tr = [h[k] for h in hist if k in h]
            if len(tr) > 1: segs.append(tr); cols.append(GREEN if age[k] >= 10 else YEL)
        trail.set_segments(segs); trail.set_colors(cols)
        xy = np.array(list(fl.values())) if fl else np.zeros((0, 2)); pts.set_offsets(xy)
        pts.set_facecolors([GREEN if age[k] >= 10 else (YEL if age[k] >= 3 else (RED if age[k] >= 2 else (1, 1, 1, .35))) for k in fl])
        pts.set_sizes([30 if age[k] >= 2 else 8 for k in fl])
        n = len(fl); n2 = sum(age[k] >= 2 for k in fl); n10 = sum(age[k] >= 10 for k in fl)
        tImg.set_text(f" 특징점 {n:3d}개 (이어서 추적 {n2:3d} · 10프레임 이상 {n10:3d})   흰 점 새로 찾음 / 빨강 2+ / 노랑 3+ / 초록 10+ 프레임 ")
    i = ix(tv, t); j = ix(tf, t)
    lV.set_data(pv[:i + 1, 0], pv[:i + 1, 1]); lF.set_data(pf[:j + 1, 0], pf[:j + 1, 1])
    if car[0]: car[0].remove()
    car[0] = axM.add_patch(FancyArrow(pv[i, 0], pv[i, 1], 1.3 * fw[i, 0], 1.3 * fw[i, 1], width=.3, head_width=.85, head_length=.7, color=BLUE, zorder=6))
    tMap.set_text(f" 주행 거리 {path[i]:5.1f} m   출발점까지 {math.hypot(pv[i,0], pv[i,1]):5.2f} m \n VIO 방향 변화 {hv[i]-hv[0]:+6.1f}°   높이 z {pv[i,2]:+5.2f} m \n 융합 − VIO 차이 {math.hypot(pf[j,0]-pv[i,0], pf[j,1]-pv[i,1]):4.2f} m ")
    q = gt <= t; lGs.set_data(gt[q], gsig[q]); vG.set_xdata([t, t])
    k = ix(gt, t); kv = ST[ix(ts, t)] if len(ST) else {}
    fixs = {-1: "위치 없음(NO FIX)", 0: "단독 측위", 1: "SBAS", 2: "RTK/DGPS"}.get(int(gs_[k]) if (len(gt) and gt[0] <= t) else -9, "대기")
    sig = f"{gsig[k]:.1f} m" if len(gt) and gt[0] <= t and np.isfinite(gsig[k]) else "—"
    used = kv.get("gnss_fix_used", "?"); rej = kv.get("gnss_rejected_fixes", "?")
    tG.set_text(f"{fixs} · σ {sig}\n융합 반영 {'예' if used == 'true' else '아니오'} · 누적 거부 {rej} · 보정쌍 {kv.get('drift_pairs','?')}")
    m = ix(tm, t); col = GREEN if good[m] else GRAY
    for ln, ang, L in [(nM, phi[m], 1.0), (nV, phiv[m], .8)]:
        th = math.radians(90 + ang); ln.set_data([0, L * math.cos(th)], [0, L * math.sin(th)])
    nM.set_color(col); th = math.radians(90 + phi[m]); tNM.set_position((1.17 * math.cos(th), 1.17 * math.sin(th))); tNM.set_color(col)
    th = math.radians(90 + phiv[m]); tNV.set_position((.95 * math.cos(th), .95 * math.sin(th)))
    tC.set_text(f"굵은 바늘 = 지자계 북, 파랑 = VIO 북 · 차이 {dif[m]:+.1f}°\n세기 {Bn[m]:.2f} µT ({100*(Bn[m]/B0-1):+.0f}%) · {'정상' if good[m] else '교란(방향 신뢰 낮음)'}")
    q = (tm <= t) & good; sD.set_offsets(np.c_[tm[q], dif[q]]); vD.set_xdata([t, t]); vZ.set_xdata([t, t]); lZ.set_data(tv[:i + 1], pv[:i + 1, 2])
    tClock.set_text(f"녹화 시각 {t:6.1f} / {TEND:.0f} s")
# ---------- 영상 ----------
img_iter = ((st(m) - T0, m) for tp, m in reader(f"{a.session}/bag", ["/oak/left/image_rect"]))
def frames():
    for t, m in img_iter:
        if t < a.t_from - 0.05: continue
        if t > min(a.to, TEND) + 0.05: break
        arr = np.frombuffer(m.data, np.uint8).reshape(m.height, m.step)[:, :m.width]
        ns = m.header.stamp.sec * 1000000000 + m.header.stamp.nanosec
        k = np.searchsorted(fl_keys, ns); best = None
        for kk in (k - 1, k):
            if 0 <= kk < len(fl_keys) and abs(int(fl_keys[kk]) - ns) < 20_000_000: best = FL[fl_keys[kk]]
        yield max(t, 0), arr, best
if a.frame is not None:
    for t, arr, fl in frames():
        draw(t, arr, fl)
        if t >= a.frame: break
    fig.savefig(a.png, dpi=100); sys.exit(0)
ff = subprocess.Popen(["ffmpeg", "-y", "-loglevel", "error", "-f", "rawvideo", "-pix_fmt", "rgba", "-s", "1920x1080", "-r", "10", "-i", "-",
                       "-c:v", "libx264", "-preset", "medium", "-crf", "20", "-pix_fmt", "yuv420p", "-movflags", "+faststart", a.out], stdin=subprocess.PIPE)
n = 0
for t, arr, fl in frames():
    draw(t, arr, fl); fig.canvas.draw(); ff.stdin.write(fig.canvas.buffer_rgba().tobytes()); n += 1
    if n % 200 == 0: print(f"{n} 프레임 (t={t:.0f} s)", flush=True)
ff.stdin.close(); ff.wait(); print("완료", n, "프레임 →", a.out)
