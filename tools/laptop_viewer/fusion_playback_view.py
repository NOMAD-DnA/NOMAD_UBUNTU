#!/usr/bin/env python3
# 2026-11-16 노트북 전용 시각화(보드 코드 아님): 융합 재생 결과 bag을 읽어 '기록된 시간 그대로' 다시 보여줌.
# 사용: python3 fusion_playback_view.py <result_bag 폴더> [배속=1] [--snapshot 초 --out 그림.png]
# 조작: 스페이스 멈춤/재생, ←/→ 10 s 이동, ↑/↓ 배속 ×2/÷2, r 처음부터, 아래 막대로 시점 이동.
# 화면: 왼쪽 큰 지도(VIO·융합 출력·차 화살표) / 오른쪽 위 나침반(차 앞이 위) / 숫자판 / 'VIO−지자계' 차이 그래프 / GPS 작은 칸.
# 나침반 바늘: 지자계 북쪽 = ZED 지자계를 ZED 자체 중력으로 기울기 보정(VIO 안 씀).
#              VIO 북쪽 = 처음 5 s 지자계 북쪽에 맞춘 뒤 VIO 방향 변화만큼 돌린 것. 두 바늘 차 = VIO 방향 드리프트 + 자기 교란.
# 교란 판정: 자기장 세기가 처음 5 s 평균의 ±15 % 밖이면 '교란'(회색).
import sys, math, argparse, numpy as np, rosbag2_py
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message
from scipy.spatial.transform import Rotation as R
import matplotlib; matplotlib.use("TkAgg")
import matplotlib.pyplot as plt
from matplotlib.widgets import Slider
from matplotlib.patches import Circle, FancyArrow, Polygon
plt.rcParams["font.family"] = "Noto Sans CJK JP"; plt.rcParams["axes.unicode_minus"] = False
FWD = np.array([-0.00453401, -0.02442952, -0.99969127])  # 카메라 앞(OAK IMU 축)
BLUE, RED, GREEN, ORANGE, GRAY = "#2a78d6", "#e34948", "#1baf7a", "#eb6834", "#9a9893"
ap = argparse.ArgumentParser(); ap.add_argument("bag"); ap.add_argument("speed", nargs="?", type=float, default=1.0)
ap.add_argument("--snapshot", type=float); ap.add_argument("--out"); a = ap.parse_args()

# ---------- 읽기 ----------
r = rosbag2_py.SequentialReader(); r.open(rosbag2_py.StorageOptions(uri=a.bag, storage_id=""), rosbag2_py.ConverterOptions("cdr", "cdr"))
types = {t.name: t.type for t in r.get_all_topics_and_types()}
want = ["/basalt/odom", "/fusion/odometry", "/fusion/global_odometry", "/fusion/status", "/gps/fix", "/zed/zed_node/imu/mag", "/zed/zed_node/imu/data"]
r.set_filter(rosbag2_py.StorageFilter(topics=[w for w in want if w in types]))
M = {w: [] for w in want}
while r.has_next():
    tp, data, _ = r.read_next(); M[tp].append(deserialize_message(data, get_message(types[tp])))
st = lambda m: m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
def odom(L):
    if not L: return np.zeros(0), np.zeros((0, 3)), np.zeros((0, 4))
    t = np.array([st(m) for m in L]); p = np.array([[m.pose.pose.position.x, m.pose.pose.position.y, m.pose.pose.position.z] for m in L])
    q = np.array([[m.pose.pose.orientation.x, m.pose.pose.orientation.y, m.pose.pose.orientation.z, m.pose.pose.orientation.w] for m in L])
    i = np.argsort(t); return t[i], p[i], q[i]
tv, pv, qv = odom(M["/basalt/odom"]); tf, pf, qf = odom(M["/fusion/odometry"]); tg, pg, _ = odom(M["/fusion/global_odometry"])
if len(tv) == 0: sys.exit("/basalt/odom 없음")
T0 = tv[0]; tv, tf, tg = tv - T0, tf - T0, tg - T0; TEND = tv[-1]
def heading(q):
    f = R.from_quat(q).apply(FWD); return np.degrees(np.unwrap(np.arctan2(f[:, 1], f[:, 0])))
hv = heading(qv); hf = heading(qf) if len(qf) else np.zeros(0)
fw = R.from_quat(qv).apply(FWD)
wrap = lambda x: (np.asarray(x) + 180) % 360 - 180

# 지자계: ZED 몸체(x 앞, y 왼, z 위)에서 ZED 가속도(저역)로 기울기 보정 → 차 앞 기준 북쪽 각(반시계 +)
Lm = M["/zed/zed_node/imu/mag"]; Li = M["/zed/zed_node/imu/data"]
tm = np.array([st(m) for m in Lm]) - T0; B = np.array([[m.magnetic_field.x, m.magnetic_field.y, m.magnetic_field.z] for m in Lm])
ti = np.array([st(m) for m in Li]) - T0; acc = np.array([[m.linear_acceleration.x, m.linear_acceleration.y, m.linear_acceleration.z] for m in Li])
k = np.ones(25) / 25; accf = np.array([np.convolve(acc[:, j], k, "same") for j in range(3)]).T          # 0.5 s 평균(50 Hz)
up = np.array([np.interp(tm, ti, accf[:, j]) for j in range(3)]).T; up /= np.linalg.norm(up, axis=1)[:, None]
xh = np.array([1.0, 0, 0]) - up[:, [0]] * up; xh /= np.linalg.norm(xh, axis=1)[:, None]; yh = np.cross(up, xh)
mh = B - np.sum(B * up, 1)[:, None] * up
phi = np.degrees(np.arctan2(np.sum(mh * yh, 1), np.sum(mh * xh, 1)))       # 지자계 북쪽(차 앞 기준, 반시계 +)
Bn = 1e6 * np.linalg.norm(B, axis=1)
s0 = tm < 5.0
B0 = Bn[s0].mean(); good = np.abs(Bn / B0 - 1) <= 0.15
phi0 = math.degrees(np.angle(np.mean(np.exp(1j * np.radians(phi[s0]))))); hv0 = np.interp(tm[s0], tv, hv).mean()
phiv = wrap(phi0 - (np.interp(tm, tv, hv) - hv0))                             # VIO가 생각하는 북쪽
dif = wrap(phi - phiv)                                                        # + : 지자계 북쪽이 VIO 북쪽보다 반시계

# GPS(첫 유효 fix 기준 동·북 m), 융합 상태
G = [(st(m) - T0, m.latitude, m.longitude, m.status.status) for m in M["/gps/fix"] if math.isfinite(m.latitude)]
gx = gy = gt = gok = np.zeros(0)
if G:
    gt, la, lo, sv = map(np.array, zip(*G)); ok0 = np.where(sv >= 0)[0]
    la0, lo0 = (la[ok0[0]], lo[ok0[0]]) if len(ok0) else (la[0], lo[0])
    gx = (lo - lo0) * 111320 * math.cos(math.radians(la0)); gy = (la - la0) * 110540; gok = sv >= 0
ST = []
for m in M["/fusion/status"]:
    kv = {v.key: v.value for s in m.status for v in s.values}; ST.append((st(m) - T0 if m.header.stamp.sec else None, kv))
ts = np.array([x[0] if x[0] is not None else np.nan for x in ST]) if ST else np.zeros(0)
if len(ts) and np.isnan(ts).all(): ts = np.linspace(0, TEND, len(ST))  # 상태 메시지에 시각이 없으면 고르게 배치

# ---------- 화면 ----------
fig = plt.figure(figsize=(16, 9.5)); fig.canvas.manager.set_window_title(f"융합 재생 보기 — {a.bag}")
gs = fig.add_gridspec(3, 3, width_ratios=[2.2, 1, 1], height_ratios=[1.25, 1, 0.9], left=.04, right=.98, top=.93, bottom=.11, wspace=.25, hspace=.35)
axM = fig.add_subplot(gs[:, 0]); axC = fig.add_subplot(gs[0, 1]); axT = fig.add_subplot(gs[0, 2]); axG = fig.add_subplot(gs[1, 1:]); axD = fig.add_subplot(gs[2, 1:])
# 지도
axM.plot(pv[:, 0], pv[:, 1], "-", color="#d6d5d0", lw=4, zorder=1, label="VIO 전체 경로(미리보기)")
lV, = axM.plot([], [], "-", color=BLUE, lw=2, zorder=3, label="VIO (+2.49° 보정)")
lF, = axM.plot([], [], "--", color=RED, lw=1.6, zorder=4, label="융합 출력")
axM.plot(pv[0, 0], pv[0, 1], "s", color=GREEN, ms=10, zorder=5, label="출발")
car = [None]; axM.set_aspect("equal"); axM.grid(alpha=.25); axM.legend(loc="upper left", fontsize=9, frameon=False)
pad = 2.0; xs = np.r_[pv[:, 0], pf[:, 0] if len(pf) else []]; ys = np.r_[pv[:, 1], pf[:, 1] if len(pf) else []]
axM.set_xlim(xs.min() - pad, xs.max() + pad); axM.set_ylim(ys.min() - pad, ys.max() + pad); axM.set_xlabel("x m"); axM.set_ylabel("y m")
axM.set_title("로봇 지도 좌표 (차 화살표 = 지금 위치·앞 방향)")
# 나침반
axC.set_aspect("equal"); axC.axis("off"); axC.set_xlim(-1.35, 1.35); axC.set_ylim(-1.35, 1.35)
axC.add_patch(Circle((0, 0), 1, fill=False, lw=2, color="#52514e"))
for d in range(0, 360, 30):
    c, s_ = math.cos(math.radians(d)), math.sin(math.radians(d)); axC.plot([.9 * c, c], [.9 * s_, s_], color="#52514e", lw=1)
axC.add_patch(Polygon([[0, .32], [-.13, -.22], [0, -.12], [.13, -.22]], closed=True, color="#52514e"))
axC.text(0, 1.18, "차 앞", ha="center", fontsize=9, color="#52514e")
nM, = axC.plot([], [], "-", lw=4, solid_capstyle="round"); nV, = axC.plot([], [], "-", lw=2.5, color=BLUE, solid_capstyle="round")
tM = axC.text(0, 0, "", fontsize=10, fontweight="bold", ha="center", va="center"); tVn = axC.text(0, 0, "N", fontsize=9, color=BLUE, ha="center", va="center")
axC.set_title("나침반 (굵은 바늘 = 지자계 북쪽, 파랑 = VIO 북쪽)", fontsize=9)
# 숫자판
axT.axis("off"); txt = axT.text(0, 1, "", va="top", ha="left", family="Noto Sans CJK JP", fontsize=9.5, transform=axT.transAxes)
# GPS
axG.set_aspect("equal"); axG.grid(alpha=.25); axG.set_title("전역 좌표: GPS 유효 점 vs 융합 전역 (첫 유효 GPS 기준 동·북 m)", fontsize=9)
axG.plot(pg[:, 0], pg[:, 1], "-", color="#d6d5d0", lw=3) if len(pg) else None
lGg, = axG.plot([], [], ".", color=ORANGE, ms=4, label="GPS 유효"); lGf, = axG.plot([], [], "-", color=GREEN, lw=2, label="융합 전역")
if len(pg): ex = 15; axG.set_xlim(pg[:, 0].min() - ex, pg[:, 0].max() + ex); axG.set_ylim(pg[:, 1].min() - ex, pg[:, 1].max() + ex)
axG.legend(loc="upper left", fontsize=8, frameon=False); tGo = axG.text(.99, .02, "", transform=axG.transAxes, ha="right", fontsize=8, color="#52514e")
# 차이 그래프
axD.scatter(tm[good], dif[good], s=2, color=GREEN, label="지자계 정상(세기 ±15 %)"); axD.scatter(tm[~good], dif[~good], s=2, color="#d6d5d0", label="교란")
axD.axhline(0, color="#52514e", lw=.8); axD.set_xlim(0, TEND); axD.set_ylim(-180, 180); axD.set_yticks(range(-180, 181, 90))
axD.set_xlabel("시간 s"); axD.set_ylabel("지자계 북 − VIO 북 °"); axD.grid(alpha=.25); axD.legend(loc="upper left", fontsize=8, frameon=False, markerscale=4)
vD = axD.axvline(0, color=ORANGE, lw=1.5)
sax = fig.add_axes([.12, .03, .76, .025]); sl = Slider(sax, "시각 s", 0, TEND, valinit=0)
S = {"t": 0.0, "play": True, "speed": a.speed, "last": None, "lock": False}
def ix(tarr, t): return max(0, min(len(tarr) - 1, np.searchsorted(tarr, t) - 1)) if len(tarr) else None
def draw(t):
    i = ix(tv, t); lV.set_data(pv[:i + 1, 0], pv[:i + 1, 1])
    j = ix(tf, t); lF.set_data(pf[:j + 1, 0], pf[:j + 1, 1]) if j is not None else None
    if car[0]: car[0].remove()
    car[0] = axM.add_patch(FancyArrow(pv[i, 0], pv[i, 1], 1.2 * fw[i, 0], 1.2 * fw[i, 1], width=.25, head_width=.7, head_length=.6, color=BLUE, zorder=6))
    m = ix(tm, t); lines = [f"시각      {t:7.1f} / {TEND:.0f} s   배속 ×{S['speed']:g}{'' if S['play'] else '  (멈춤)'}", ""]
    lines += [f"VIO 차방향    {wrap(hv[i]):+7.1f}°  (출발 대비 {hv[i] - hv[0]:+6.1f}°)"]
    if j is not None: lines += [f"융합 차방향   {wrap(hf[j]):+7.1f}°  (VIO와 {wrap(hf[j] - hv[i]):+5.1f}°)"]
    lines += [f"VIO 위치 x,y,z  {pv[i,0]-pv[0,0]:+6.2f} {pv[i,1]-pv[0,1]:+6.2f} {pv[i,2]-pv[0,2]:+6.2f} m"]
    if j is not None: lines += [f"융합−VIO 수평  {math.hypot(pf[j,0]-pv[i,0], pf[j,1]-pv[i,1]):6.2f} m"]
    if m is not None:
        g_ = good[m]; col = GREEN if g_ else GRAY
        for ln, ang, L in [(nM, phi[m], 1.0), (nV, phiv[m], .82)]:
            th = math.radians(90 + ang); ln.set_data([0, L * math.cos(th)], [0, L * math.sin(th)])
        nM.set_color(col); th = math.radians(90 + phi[m]); tM.set_position((1.18 * math.cos(th), 1.18 * math.sin(th))); tM.set_text("N"); tM.set_color(col)
        th = math.radians(90 + phiv[m]); tVn.set_position((.95 * math.cos(th), .95 * math.sin(th)))
        lines += ["", f"지자계 세기   {Bn[m]:5.2f} µT (출발 {B0:.2f}, {100*(Bn[m]/B0-1):+4.0f} %)", f"지자계 상태   {'정상' if g_ else '교란 — 방향 믿지 말 것'}",
                  f"지자계북−VIO북 {dif[m]:+6.1f}°"]
    if len(ST):
        kv = ST[ix(ts, t)][1]
        lines += ["", f"융합 모드     {kv.get('mode','?')} / {kv.get('gnss_fusion_mode','?')}", f"GNSS 사용 {kv.get('gnss_fix_used','?')}  거부 {kv.get('gnss_rejected_fixes','?')}  σ {kv.get('gnss_sigma_m','?')}",
                  f"drift 쌍 {kv.get('drift_pairs','?')}  맞춤 {kv.get('drift_fit','?')}"]
    txt.set_text("\n".join(lines))
    if len(gt):
        q = (gt <= t) & gok; lGg.set_data(gx[q], gy[q])
        if len(pg):
            x0, x1 = axG.get_xlim(); y0, y1 = axG.get_ylim(); out = q & ((gx < x0) | (gx > x1) | (gy < y0) | (gy > y1)); tGo.set_text(f"화면 밖 GPS {out.sum()}개 / 유효 {q.sum()}개 (전체 fix {(gt <= t).sum()})")
    k_ = ix(tg, t); lGf.set_data(pg[:k_ + 1, 0], pg[:k_ + 1, 1]) if k_ is not None else None
    vD.set_xdata([t, t])
    S["lock"] = True; sl.set_val(t); S["lock"] = False
    fig.suptitle(f"VIO+GNSS 융합 재생 보기 — 녹화 시간 {t:.1f} s", fontsize=11)
if a.snapshot is not None:
    draw(a.snapshot); fig.savefig(a.out or "snapshot.png", dpi=100); sys.exit(0)
import time
def on_slide(v):
    if not S["lock"]: S["t"] = float(v); S["last"] = None
sl.on_changed(on_slide)
def on_key(e):
    if e.key == " ": S["play"] = not S["play"]
    elif e.key == "right": S["t"] = min(TEND, S["t"] + 10)
    elif e.key == "left": S["t"] = max(0, S["t"] - 10)
    elif e.key == "up": S["speed"] *= 2
    elif e.key == "down": S["speed"] /= 2
    elif e.key == "r": S["t"] = 0
    S["last"] = None
fig.canvas.mpl_connect("key_press_event", on_key)
plt.ion(); plt.show()
while plt.fignum_exists(fig.number):
    now = time.monotonic()
    if S["play"] and S["last"] is not None: S["t"] = min(TEND, S["t"] + (now - S["last"]) * S["speed"])
    S["last"] = now; draw(S["t"]); plt.pause(0.1)
