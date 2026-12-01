#!/usr/bin/env python3
# 2026-11-16 노트북 전용 야외 시험 보기 화면(보드 코드 아님, 차량 명령 없음).
# window_xy 융합기(VIO 좌표 기준 + 초기 yaw 정렬 + GNSS xy 최적화)의 위치추정을 실시간으로 본다.
#  - 실시간: 운영 GUI의 관전 중계(relay, 기본 127.0.0.1:8768)에 관전자로 접속. 새 보드 구독 없음.
#      python3 windowxy_field_view.py --relay 127.0.0.1:8768
#  - 녹화 확인: 노트북 재생 결과 bag으로 같은 화면을 띄움.
#      python3 windowxy_field_view.py --bag <result_bag> [--speed 4]
# 조작: c = 궤적 지우기, q = 종료.
import argparse, json, math, sys, threading, time, collections
import numpy as np
import matplotlib; matplotlib.use("TkAgg")
import matplotlib.pyplot as plt
plt.rcParams["font.family"] = "Noto Sans CJK JP"; plt.rcParams["axes.unicode_minus"] = False
GUI_DIR = "/home/user/samba/shared/NOMAD_모듈별_통합_20261104/NOMAD_실물시험앱_20261106/laptop_monitor"
FWD = np.array([-0.00453401, -0.02442952, -0.99969127])  # 카메라 앞(OAK IMU 축)
BLUE, GREEN, ORANGE, GRAY, RED, INK = "#2a78d6", "#1baf7a", "#eb6834", "#b9b8b3", "#e34948", "#0b0b0b"
FIX_NAMES = {-1: "위치 없음", 0: "단독", 1: "SBAS", 2: "RTK"}

class State:
    def __init__(s):
        s.lock = threading.Lock(); s.reset()
        s.conn = "대기"
    def reset(s):
        s.fus = collections.deque(maxlen=20000); s.gnss = collections.deque(maxlen=5000)
        s.vals = {}; s.mode = "?"; s.gtel = {}; s.hist = collections.deque(maxlen=5000); s.t0 = None; s.yaw = None; s.last_gt = None
    def pose(s, t, x, y, q):
        with s.lock:
            if s.t0 is None: s.t0 = t
            s.fus.append((t, x, y))
            from scipy.spatial.transform import Rotation as R
            f = R.from_quat(q).apply(FWD); s.yaw = math.atan2(f[1], f[0])
    def fusion(s, t, mode, vals):
        with s.lock:
            if s.t0 is None: s.t0 = t
            s.mode = mode or "?"; s.vals = vals
            try:
                gt = float(vals.get("viewer_wxy_gnss_t", "nan"))
                if math.isfinite(gt) and gt != s.last_gt:
                    s.last_gt = gt
                    s.gnss.append((gt, float(vals["viewer_wxy_gnss_out_x"]), float(vals["viewer_wxy_gnss_out_y"]),
                                   float(vals.get("viewer_wxy_gnss_sigma_m", "nan")), vals.get("viewer_wxy_aligned") == "true"))
            except (KeyError, ValueError): pass
            def f(k):
                try: return float(vals.get(k, "nan"))
                except ValueError: return float("nan")
            s.hist.append((t, f("viewer_wxy_gnss_sigma_m"), f("viewer_wxy_fit_sigma_yaw_deg")))
    def gnss_tel(s, ev):
        with s.lock: s.gtel = ev

def relay_thread(st, host, port):
    sys.path.insert(0, GUI_DIR)
    from relay import RelayClient  # 공유 GUI의 읽기 전용 관전 클라이언트(수정하지 않고 가져다 씀)
    def on_packet(board, ev):
        k, src = ev.get("kind"), ev.get("source")
        if k == "pose" and src == "fusion":
            st.pose(ev["t"], ev["x"], ev["y"], [ev["qx"], ev["qy"], ev["qz"], ev["qw"]])
        elif k == "telemetry" and src == "fusion" and ev.get("received"):
            st.fusion(ev.get("t") or time.time(), ev.get("mode"), ev.get("values") or {})
        elif k == "telemetry" and src == "gnss":
            st.gnss_tel(ev)
    def on_progress(p): st.conn = f"{p.get('state')} {p.get('host')}:{p.get('port')}" + (f" ({p['error']})" if p.get("error") else "")
    RelayClient(host, port, on_packet, on_progress).run()

def bag_thread(st, bag, speed):
    import rosbag2_py
    from rclpy.serialization import deserialize_message
    from rosidl_runtime_py.utilities import get_message
    r = rosbag2_py.SequentialReader(); r.open(rosbag2_py.StorageOptions(uri=bag, storage_id=""), rosbag2_py.ConverterOptions("cdr", "cdr"))
    ty = {t.name: t.type for t in r.get_all_topics_and_types()}
    r.set_filter(rosbag2_py.StorageFilter(topics=[t for t in ("/fusion/odometry", "/fusion/status", "/gps/fix", "/gps/quality") if t in ty]))
    st.conn = f"녹화 재생 ×{speed:g}: {bag}"
    wall0 = time.monotonic(); b0 = None; fix = {}
    while r.has_next():
        tp, d, tr = r.read_next(); m = deserialize_message(d, get_message(ty[tp])); tb = tr * 1e-9
        if b0 is None: b0 = tb
        wait = (tb - b0) / speed - (time.monotonic() - wall0)
        if wait > 0: time.sleep(wait)
        t = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
        if tp == "/fusion/odometry":
            p, q = m.pose.pose.position, m.pose.pose.orientation; st.pose(t, p.x, p.y, [q.x, q.y, q.z, q.w])
        elif tp == "/fusion/status":
            vals = {v.key: v.value for s in m.status if s.name == "fusion" for v in s.values}; st.fusion(t, vals.get("mode"), vals)
        elif tp == "/gps/fix":
            fix.update(fix_type=m.status.status, h_acc_m=math.sqrt(m.position_covariance[0]) if m.position_covariance[0] > 0 else None); st.gnss_tel(dict(fix))
        elif tp == "/gps/quality":
            fix.update(satellites=getattr(m, "satellites_used", None), pdop=getattr(m, "pdop", None)); st.gnss_tel(dict(fix))
    st.conn += " — 끝"

def main():
    ap = argparse.ArgumentParser(); ap.add_argument("--relay", default=None); ap.add_argument("--bag"); ap.add_argument("--speed", type=float, default=1.0)
    ap.add_argument("--snapshot", type=float, help="녹화 모드: 이 시각(녹화 초)까지 읽고 그림 저장"); ap.add_argument("--out")
    a = ap.parse_args(); st = State()
    if a.bag:
        threading.Thread(target=bag_thread, args=(st, a.bag, 1e9 if a.snapshot else a.speed), daemon=True).start()
    else:
        host, port = (a.relay or "127.0.0.1:8768").rsplit(":", 1)
        threading.Thread(target=relay_thread, args=(st, host, int(port)), daemon=True).start()
    fig = plt.figure(figsize=(15, 9)); gs = fig.add_gridspec(2, 2, width_ratios=[1.6, 1], height_ratios=[2.2, 1], hspace=.32, wspace=.18, left=.05, right=.98, top=.92, bottom=.07)
    axM = fig.add_subplot(gs[:, 0]); axT = fig.add_subplot(gs[0, 1]); axH = fig.add_subplot(gs[1, 1])
    fig.canvas.manager.set_window_title("window_xy 야외 시험 보기 (차량 명령 없음)")
    def key(e):
        if e.key == "c":
            with st.lock: st.reset()
    fig.canvas.mpl_connect("key_press_event", key)
    def draw():
        with st.lock:
            fus = np.array(st.fus) if st.fus else np.zeros((0, 3)); gn = list(st.gnss); v = dict(st.vals); g = dict(st.gtel); hist = np.array(st.hist) if st.hist else np.zeros((0, 3)); yaw = st.yaw; mode = st.mode; t0 = st.t0
        axM.cla(); axM.set_aspect("equal", adjustable="datalim"); axM.grid(alpha=.3)
        if len(fus): axM.plot(fus[:, 1], fus[:, 2], color=BLUE, lw=2, label="융합 위치 (차량이 쓰는 값, VIO 좌표)")
        pre = [x for x in gn if not x[4]]; post = [x for x in gn if x[4]]
        if pre: p = np.array(pre); axM.scatter(p[:, 1], p[:, 2], s=8, color=GRAY, label="GNSS (정렬 전, 회전 안 됨)")
        if post:
            p = np.array(post); sc = axM.scatter(p[:, 1], p[:, 2], s=14, c=np.clip(p[:, 3], 0, 5), cmap="autumn_r", vmin=0, vmax=5, label="GNSS (정렬 후, VIO 좌표로 변환)", zorder=3)
        if len(fus) and yaw is not None:
            x, y = fus[-1, 1], fus[-1, 2]; axM.annotate("", xy=(x + 1.2 * math.cos(yaw), y + 1.2 * math.sin(yaw)), xytext=(x, y), arrowprops=dict(arrowstyle="-|>", color=BLUE, lw=2.5))
            axM.plot(fus[0, 1], fus[0, 2], "ks", ms=8, label="출발")
        axM.legend(loc="upper left", fontsize=9); axM.set_xlabel("x (m)"); axM.set_ylabel("y (m)")
        axM.set_title("지도 — 차량 출력 좌표(VIO 기준). GNSS 점 색 = hAcc (노랑 작음 → 빨강 큼, 0~5 m)", fontsize=10)
        def fv(k, fmt="{:.2f}"):
            try:
                x = float(v.get(k, "nan")); return fmt.format(x) if math.isfinite(x) else "—"
            except ValueError: return v.get(k, "—")
        aligned = v.get("viewer_wxy_aligned") == "true"
        lines = [f"연결: {st.conn}", "",
                 f"융합 상태 : {mode}" + ("   ⚠ VIO 실패" if v.get("vio_failed") == "true" else ""),
                 f"융합 모드 : {v.get('gnss_fusion_mode', '?')}", "",
                 f"GNSS      : {FIX_NAMES.get(g.get('fix_type'), g.get('fix_type'))} · hAcc {g.get('h_acc_m') if g.get('h_acc_m') is not None else '—'} m · 위성 {g.get('satellites', '—')}",
                 f"융합에 쓴 σ: {fv('viewer_wxy_gnss_sigma_m')} m", "",
                 "초기 정렬 " + ("✔ 완료" if aligned else "… 진행 중"),
                 f"  쌍 개수      : {v.get('viewer_wxy_pairs', '—')} (최소 10)",
                 f"  직진 범위    : {fv('viewer_wxy_fit_span_m', '{:.1f}')} m (최소 5)",
                 f"  정렬 각 오차 : {fv('viewer_wxy_fit_sigma_yaw_deg', '{:.1f}')}° (3° 이하면 확정)",
                 f"  정렬 각      : {fv('viewer_wxy_fit_yaw_deg', '{:.1f}')}°",
                 f"  정렬 시각    : {fv('viewer_wxy_aligned_t', '{:.1f}') if aligned else '—'}", "",
                 f"창 안 GNSS 프레임: {v.get('windowxy_frames_with_gnss', '—')} · 풀이 {v.get('solves', '—')}회 · {fv('solve_ms', '{:.0f}')} ms",
                 f"VIO 재시작 epoch: {v.get('vio_epoch', '—')}"]
        axT.cla(); axT.axis("off"); axT.text(0, 1, "\n".join(lines), va="top", fontsize=11, family="Noto Sans CJK JP", transform=axT.transAxes)
        axH.cla(); axH.grid(alpha=.3)
        if len(hist) and t0 is not None:
            tt = hist[:, 0] - t0; axH.plot(tt, hist[:, 1], color=ORANGE, lw=1.4, label="GNSS σ (hAcc) m"); axH.plot(tt, hist[:, 2], color=GREEN, lw=1.4, label="정렬 각 오차 °")
            axH.axhline(3, color=GREEN, ls=":", lw=1); axH.set_ylim(0, 12); axH.legend(loc="upper right", fontsize=8)
        axH.set_xlabel("시간 s"); axH.set_title("GNSS 정확도와 정렬 각 오차", fontsize=10)
        fig.suptitle("window_xy 융합 야외 시험 — 위치추정 보기 (차량 명령 없음)", fontsize=13)
    if a.snapshot is not None:
        while True:
            time.sleep(0.5)
            with st.lock:
                done = st.t0 is not None and st.fus and st.fus[-1][0] - st.t0 >= a.snapshot
            if done or st.conn.endswith("끝"): break
        draw(); fig.savefig(a.out or "field_view.png", dpi=90); return
    plt.ion(); plt.show()
    while plt.fignum_exists(fig.number):
        draw(); plt.pause(0.5)

if __name__ == "__main__":
    main()
