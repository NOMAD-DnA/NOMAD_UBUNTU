#!/usr/bin/env python3
# 2026-11-16 노트북 전용 시각화(live_fusion_view.py 사본 + 방향·자기장 패널). 보드 코드 아님.
# 위: GPS vs 융합 전역 / VIO vs 융합 출력. 아래: 차 방향(VIO·융합·지자계 기반) / 자기장 세기.
# 지자계 기반 차 방향 = VIO 차 방향 − (지자계 world 방위 변화). 지자계 → OAK IMU 회전은 mag_check_20261116(보정 파일 체인, 중력 검증 0.1°).
# 북쪽 기준 없음: 처음 5 s 지자계 방위를 0점으로 둠(시작 시 VIO 방향과 같게 보이게).
import math, threading, rclpy, numpy as np
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from nav_msgs.msg import Odometry
from sensor_msgs.msg import NavSatFix, MagneticField
from diagnostic_msgs.msg import DiagnosticArray
from scipy.spatial.transform import Rotation as R
import matplotlib; matplotlib.use("TkAgg"); import matplotlib.pyplot as plt
plt.rcParams["font.family"] = "Noto Sans CJK JP"; plt.rcParams["axes.unicode_minus"] = False
Q_OAK_ZED = R.from_quat([-0.44602, 0.46191, 0.54020, 0.54396])   # xyzw (wxyz [0.54396,-0.44602,0.46191,0.54020])
FWD = np.array([-0.00453401, -0.02442952, -0.99969127])            # 카메라 앞(OAK IMU 축)
D = {"vio": [], "fus": [], "glob": [], "gps": [], "gps_bad": [], "status": "", "hv": [], "hf": [], "hm": [], "B": []}
lock = threading.Lock(); origin = {}; S = {"t0": None, "q_vio": None, "az0": [], "az_prev": None, "az_unw": 0.0}
def stamp(m): return m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
def head(q):  # 차 방향(°, world x에서 반시계)
    f = R.from_quat(q).apply(FWD); return math.degrees(math.atan2(f[1], f[0]))
class V(Node):
    def __init__(s):
        super().__init__("nomad_fusion_live_view_mag")
        q = QoSProfile(depth=50); q.reliability = ReliabilityPolicy.BEST_EFFORT
        s.create_subscription(Odometry, "/basalt/odom", lambda m: s.add("vio", m), q)
        s.create_subscription(Odometry, "/fusion/odometry", lambda m: s.add("fus", m), q)
        s.create_subscription(Odometry, "/fusion/global_odometry", lambda m: s.add("glob", m), q)
        s.create_subscription(NavSatFix, "/gps/fix", s.gps, q)
        s.create_subscription(MagneticField, "/zed/zed_node/imu/mag", s.mag, q)
        s.create_subscription(DiagnosticArray, "/fusion/status", s.st, 10)
    def t(s, m):
        if S["t0"] is None: S["t0"] = stamp(m)
        return stamp(m) - S["t0"]
    def add(s, k, m):
        p = m.pose.pose.position; o = m.pose.pose.orientation; qq = [o.x, o.y, o.z, o.w]; tt = s.t(m)
        with lock:
            D[k].append((p.x, p.y, p.z))
            if k == "vio": S["q_vio"] = qq; D["hv"].append((tt, head(qq)))
            if k == "fus": D["hf"].append((tt, head(qq)))
    def mag(s, m):
        if S["q_vio"] is None: return
        tt = s.t(m); b = np.array([m.magnetic_field.x, m.magnetic_field.y, m.magnetic_field.z])
        Rw = R.from_quat(S["q_vio"]); mw = Rw.apply(Q_OAK_ZED.apply(b))
        az = math.degrees(math.atan2(mw[1], mw[0]))
        if S["az_prev"] is not None: S["az_unw"] += (az - S["az_prev"] + 180) % 360 - 180
        else: S["az_unw"] = az
        S["az_prev"] = az
        if tt < 5.0: S["az0"].append(S["az_unw"])
        if not S["az0"]: return
        hv = head(S["q_vio"]); hm = hv - (S["az_unw"] - float(np.mean(S["az0"])))
        hm = (hm + 180) % 360 - 180
        with lock: D["hm"].append((tt, hm)); D["B"].append((tt, 1e6 * float(np.linalg.norm(b))))
    def gps(s, m):
        if not (math.isfinite(m.latitude) and math.isfinite(m.longitude)): return
        if "lat" not in origin: origin["lat"], origin["lon"] = m.latitude, m.longitude
        x = (m.longitude - origin["lon"]) * 111320 * math.cos(math.radians(origin["lat"])); y = (m.latitude - origin["lat"]) * 110540
        with lock: D["gps" if m.status.status >= 0 else "gps_bad"].append((x, y))
    def st(s, m):
        kv = {v.key: v.value for st in m.status for v in st.values}
        keep = ["mode", "gnss_sigma_m", "gnss_fix_used", "gnss_rejected_fixes", "drift_pairs", "drift_fit", "drift_following", "drift_target_offset_m", "gnss_weight_reasons"]
        with lock: D["status"] = "  ".join(f"{k}={kv[k]}" for k in keep if k in kv)[:260]
rclpy.init(); node = V(); threading.Thread(target=rclpy.spin, args=(node,), daemon=True).start()
fig = plt.figure(figsize=(16, 10)); gs = fig.add_gridspec(2, 2, height_ratios=[3, 2])
ax = [fig.add_subplot(gs[0, 0]), fig.add_subplot(gs[0, 1]), fig.add_subplot(gs[1, 0]), fig.add_subplot(gs[1, 1])]
plt.ion(); plt.show()
def wrapline(xy):  # ±180 넘어갈 때 선이 화면을 가로지르지 않게 끊기
    if not xy: return [], []
    t, h = map(np.array, zip(*xy)); h = h.astype(float); j = np.where(np.abs(np.diff(h)) > 180)[0] + 1
    return np.insert(t, j, np.nan), np.insert(h, j, np.nan)
while plt.fignum_exists(fig.number):
    with lock: d = {k: list(v) if isinstance(v, list) else v for k, v in D.items()}
    for a in ax: a.cla(); a.grid(alpha=.3)
    ax[0].set_aspect("equal"); ax[1].set_aspect("equal")
    if d["gps"]: g = list(zip(*d["gps"])); ax[0].plot(g[0], g[1], ".", color="orange", ms=5, label=f"GPS 유효 {len(d['gps'])}")
    if d["glob"]: q = list(zip(*d["glob"])); ax[0].plot(q[0], q[1], "-", color="tab:green", lw=2, label="융합 전역(fusion_map)")
    ax[0].set_title("전역 좌표: GPS 점 vs 융합 (첫 GPS 기준 동·북 m)"); ax[0].legend(loc="best", fontsize=9)
    if d["vio"]: v = list(zip(*d["vio"])); ax[1].plot(v[0], v[1], "-", color="tab:blue", lw=1.5, label="VIO (+2.49° 보정)")
    if d["fus"]: f = list(zip(*d["fus"])); ax[1].plot(f[0], f[1], "--", color="tab:red", lw=1.5, label="융합 출력(odom)")
    ax[1].set_title("로봇 지도 좌표: VIO vs 융합 출력"); ax[1].legend(loc="best", fontsize=9)
    for k, c, lab, lw in [("hm", "tab:orange", "지자계 기반 차 방향(시작 5 s에 맞춤)", 1.0), ("hv", "tab:blue", "VIO 차 방향", 2.0), ("hf", "tab:red", "융합 차 방향", 1.2)]:
        x, y = wrapline(d[k]); ax[2].plot(x, y, "-" if k != "hf" else "--", color=c, lw=lw, label=lab)
    ax[2].set_ylim(-185, 185); ax[2].set_yticks(range(-180, 181, 45)); ax[2].set_xlabel("시간 s"); ax[2].set_ylabel("차 방향 °")
    ax[2].set_title("차 방향 비교 (실내: 주행 중 지자계는 교란으로 크게 흔들림)"); ax[2].legend(loc="lower left", fontsize=8)
    if d["B"]: b = list(zip(*d["B"])); ax[3].plot(b[0], b[1], "-", color="tab:gray", lw=1)
    ax[3].set_xlabel("시간 s"); ax[3].set_ylabel("|B| µT (메시지 값×1e6)"); ax[3].set_title("자기장 세기 (지구 자기장 약 50 µT와 단위 불일치, 원인 미확인)")
    if d["hm"] and d["hv"]:
        ax[2].text(0.99, 0.97, f"지금: VIO {d['hv'][-1][1]:+.1f}°  지자계 기반 {d['hm'][-1][1]:+.1f}°  차 {((d['hv'][-1][1]-d['hm'][-1][1]+180)%360-180):+.1f}°", transform=ax[2].transAxes, ha="right", va="top", fontsize=9, bbox=dict(fc="white", alpha=.7))
    fig.suptitle(d["status"] or "융합 상태 대기 중", fontsize=9); fig.tight_layout()
    plt.pause(0.5)
