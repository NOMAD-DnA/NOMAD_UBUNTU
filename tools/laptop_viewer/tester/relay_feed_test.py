#!/usr/bin/env python3
"""시험용: 융합 재생 결과 bag을 공유 GUI의 RelayServer(관전 중계)로 흘려보낸다.
monitor_probe가 보내는 것과 같은 모양(pose fusion · telemetry fusion · telemetry gnss)으로 만들어
서브 GUI의 '중계 연결' 경로를 노트북에서 그대로 시험한다. 보드·차량과 무관.
사용: python3 relay_feed_test.py <result_bag> [--port 18768] [--speed 4]"""
import argparse, math, sys, time
GUI_DIR = "/home/user/samba/shared/NOMAD_모듈별_통합_20261104/NOMAD_실물시험앱_20261106/laptop_monitor"
sys.path.insert(0, GUI_DIR)
from relay import RelayServer
import rosbag2_py
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message

ap = argparse.ArgumentParser(); ap.add_argument("bag"); ap.add_argument("--port", type=int, default=18768); ap.add_argument("--speed", type=float, default=4.0)
a = ap.parse_args()
srv = RelayServer(host="127.0.0.1", port=a.port); srv.start(); print("relay listening", a.port, flush=True)
r = rosbag2_py.SequentialReader(); r.open(rosbag2_py.StorageOptions(uri=a.bag, storage_id=""), rosbag2_py.ConverterOptions("cdr", "cdr"))
ty = {t.name: t.type for t in r.get_all_topics_and_types()}
r.set_filter(rosbag2_py.StorageFilter(topics=[t for t in ("/fusion/odometry", "/fusion/status", "/gps/fix", "/gps/quality") if t in ty]))
st = lambda m: m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
wall0 = time.monotonic(); b0 = None; gq = {}; sent = {"pose": 0, "fusion": 0, "gnss": 0}; rej = 0
while r.has_next():
    tp, d, tr = r.read_next(); m = deserialize_message(d, get_message(ty[tp])); tb = tr * 1e-9
    if b0 is None: b0 = tb
    w = (tb - b0) / a.speed - (time.monotonic() - wall0)
    if w > 0: time.sleep(w)
    t = st(m)
    if t <= 0: continue
    if tp == "/fusion/odometry":
        p, q = m.pose.pose.position, m.pose.pose.orientation
        ev = {"kind": "pose", "source": "fusion", "t": t, "x": p.x, "y": p.y, "z": p.z, "qx": q.x, "qy": q.y, "qz": q.z, "qw": q.w,
              "frame_id": m.header.frame_id, "child_frame_id": m.child_frame_id}; key = "pose"
    elif tp == "/fusion/status":
        vals = {v.key[:64]: v.value[:80] for s in m.status if s.name == "fusion" for v in s.values}
        mode = next((s.message for s in m.status if s.name == "fusion"), "")
        ev = {"kind": "telemetry", "source": "fusion", "received": True, "t": t, "mode": mode, "values": vals}; key = "fusion"
    elif tp == "/gps/quality":
        gq = {"satellites": getattr(m, "satellites_used", None), "pdop": getattr(m, "pdop", None)}; continue
    else:
        h = math.sqrt(m.position_covariance[0]) if m.position_covariance[0] > 0 else None
        ev = {"kind": "telemetry", "source": "gnss", "t": t, "fix_type": int(m.status.status), "h_acc_m": h, **gq}
        if not math.isfinite(m.latitude): ev.pop("h_acc_m", None)
        key = "gnss"
    before = srv.status().get("rejected", 0) if isinstance(srv.status(), dict) else 0
    srv.publish("pi", ev); sent[key] += 1
print("done", sent, srv.status(), flush=True)
time.sleep(5); srv.close()
