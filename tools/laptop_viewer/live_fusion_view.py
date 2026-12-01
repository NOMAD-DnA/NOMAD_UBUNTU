#!/usr/bin/env python3
# 2026-11-16 노트북 전용 시각화: 녹화 재생 중 VIO·융합·GNSS를 실시간으로 그림 (보드 코드 아님)
import math, threading, json, rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from nav_msgs.msg import Odometry
from sensor_msgs.msg import NavSatFix
from diagnostic_msgs.msg import DiagnosticArray
import matplotlib; matplotlib.use("TkAgg"); import matplotlib.pyplot as plt
plt.rcParams["font.family"] = "Noto Sans CJK JP"
D = {"vio": [], "fus": [], "glob": [], "gps": [], "gps_bad": [], "status": ""}; lock = threading.Lock(); origin = {}
class V(Node):
    def __init__(s):
        super().__init__("nomad_fusion_live_view")
        q = QoSProfile(depth=50); q.reliability = ReliabilityPolicy.BEST_EFFORT
        s.create_subscription(Odometry, "/basalt/odom", lambda m: s.add("vio", m), q)
        s.create_subscription(Odometry, "/fusion/odometry", lambda m: s.add("fus", m), q)
        s.create_subscription(Odometry, "/fusion/global_odometry", lambda m: s.add("glob", m), q)
        s.create_subscription(NavSatFix, "/gps/fix", s.gps, q)
        s.create_subscription(DiagnosticArray, "/fusion/status", s.st, 10)
    def add(s, k, m):
        p = m.pose.pose.position
        with lock: D[k].append((p.x, p.y, p.z))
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
fig, ax = plt.subplots(1, 2, figsize=(15, 7)); plt.ion(); plt.show()
while plt.fignum_exists(fig.number):
    with lock: d = {k: list(v) if isinstance(v, list) else v for k, v in D.items()}
    for a in ax: a.cla(); a.set_aspect("equal"); a.grid(alpha=.3)
    if d["gps"]: g = list(zip(*d["gps"])); ax[0].plot(g[0], g[1], ".", color="orange", ms=5, label=f"GPS 유효 {len(d['gps'])}")
    if d["glob"]: q = list(zip(*d["glob"])); ax[0].plot(q[0], q[1], "-", color="tab:green", lw=2, label="융합 전역(fusion_map)")
    ax[0].set_title("전역 좌표: GPS 점 vs 융합 (첫 GPS 기준 동·북 m)"); ax[0].legend(loc="best", fontsize=9)
    if d["vio"]: v = list(zip(*d["vio"])); ax[1].plot(v[0], v[1], "-", color="tab:blue", lw=1.5, label="VIO")
    if d["fus"]: f = list(zip(*d["fus"])); ax[1].plot(f[0], f[1], "--", color="tab:red", lw=1.5, label="융합 출력(odom)")
    ax[1].set_title("로봇 지도 좌표: VIO vs 융합 출력"); ax[1].legend(loc="best", fontsize=9)
    fig.suptitle(d["status"] or "융합 상태 대기 중", fontsize=9)
    plt.pause(0.5)
