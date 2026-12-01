#!/usr/bin/env python3
"""거르기 기준(10 s 이동 차이) 슬라이더 HTML (노트북 시각화 전용).
사용: python3 make_gate_slider_html.py <출력.html> <제목> <기준m>:<make_replay_html 결과.html>[:<재생 폴더>[:<이름>]] [...]
재생 폴더를 주면 융합·VIO 높이(z)를, REC를 주면 GNSS 높이도 넣어 3D로 본다.
환경 REC=<녹화 폴더> 를 주면 지자계(/zed/zed_node/imu/mag)도 넣는다.
- 슬라이더: 각 GNSS의 '10 s 동안 GNSS 이동 − VIO 이동' 차이가 기준 이하이면 통과(단순 계산, 추정).
- 실제 재생: 기준별 재생 결과에서 융합기가 실제로 쓴 GNSS와 융합 궤적(슬라이더에 가장 가까운 기준).
"""
import sys, re, json, os, math
import numpy as np

out, title = sys.argv[1], sys.argv[2]
runs = []
for a in sys.argv[3:]:
    th, p, *rd = a.split(':', 3)
    D = json.loads(re.search(r'const D=(\{.*?\});\n', open(p, encoding='utf-8').read(), re.S).group(1))
    D['_dir'] = rd[0] if rd else None; D['_label'] = rd[1] if len(rd) > 1 else f'{float(th):g} m 재생'
    runs.append((float(th), D))
runs.sort(key=lambda x: x[0])
base = runs[-1][1]  # GNSS·VIO는 모든 재생이 같은 원본 (VIO는 가장 큰 기준 재생의 맞춤 사용)
g = base['g']
nan = lambda a: np.array([np.nan if x is None else x for x in a], float)
t, e, n = nan(g['t']), nan(g['e']), nan(g['n'])
sol = np.array(g['sol'])
vt, vx, vy = nan(base['v']['t']), nan(base['v']['x']), nan(base['v']['y'])
ok = (sol != 1) & np.isfinite(e)
W = 10.0
mis = np.full(len(t), np.nan)
for i in np.flatnonzero(ok):
    j = np.flatnonzero(ok & (t >= t[i] - W - 0.5) & (t <= t[i] - W + 0.5))
    if not len(j):
        continue
    j = j[0]
    dg = np.array([e[i] - e[j], n[i] - n[j]])
    dl = np.array([np.interp(t[i], vt, vx) - np.interp(t[j], vt, vx), np.interp(t[i], vt, vy) - np.interp(t[j], vt, vy)])
    mis[i] = np.linalg.norm(dg - dl)
r = lambda x: [None if not np.isfinite(v) else round(float(v), 2) for v in x]
# ---- 진행 방향(이동 1 s 동안 0.5 m 이상일 때), 북=0°, 시계방향 + (나침반 방향)
def course(T, X, Y, step=1.0, vmin=0.5):
    T, X, Y = np.asarray(T, float), np.asarray(X, float), np.asarray(Y, float)
    tt = np.arange(T[0] + step, T[-1], 0.5) if len(T) > 2 else np.array([])
    x1, y1 = np.interp(tt, T, X), np.interp(tt, T, Y); x0, y0 = np.interp(tt - step, T, X), np.interp(tt - step, T, Y)
    d = np.hypot(x1 - x0, y1 - y0); m = d >= vmin * step
    return tt[m], np.degrees(np.arctan2(x1 - x0, y1 - y0))[m]
mag = None
if os.environ.get('REC'):
    import rosbag2_py
    from rclpy.serialization import deserialize_message
    from rosidl_runtime_py.utilities import get_message
    rd = rosbag2_py.SequentialReader(); rd.open(rosbag2_py.StorageOptions(uri=os.environ['REC'] + '/bag', storage_id='sqlite3'), rosbag2_py.ConverterOptions('cdr', 'cdr'))
    ty = {x.name: x.type for x in rd.get_all_topics_and_types()}; rd.set_filter(rosbag2_py.StorageFilter(topics=['/zed/zed_node/imu/mag']))
    M = []
    while rd.has_next():
        tp, d, ts = rd.read_next(); m = deserialize_message(d, get_message(ty[tp]))
        M.append([m.header.stamp.sec + m.header.stamp.nanosec * 1e-9, m.magnetic_field.x, m.magnetic_field.y, m.magnetic_field.z])
    M = np.array(sorted(M)); M[:, 0] -= base['t0']
    tb = np.arange(max(0, M[0, 0]), M[-1, 0], 0.5)  # 0.5 s 평균
    k = np.searchsorted(M[:, 0], tb); B = np.array([M[a:b, 1:].mean(0) if b > a else [np.nan] * 3 for a, b in zip(k[:-1], k[1:])]); tb = tb[:-1]
    B *= 1e6  # 원시 값 ×10⁶
    raw = np.degrees(np.arctan2(B[:, 1], B[:, 0]))
    # 원시 방향을 융합 진행 방향(가장 큰 기준 재생, 움직일 때)에 부호·상수 맞춤 (보기용)
    ct, cc = course(runs[-1][1]['f']['t'], runs[-1][1]['f']['x'], runs[-1][1]['f']['y'])
    best = None
    for sg in (1, -1):
        h = sg * np.interp(ct, tb, np.unwrap(np.radians(raw)))
        z = np.exp(1j * (np.radians(cc) - h)); off = np.angle(np.nanmean(z)); spread = 1 - abs(np.nanmean(z))
        if best is None or spread < best[0]: best = (spread, sg, off)
    _, sg, off = best
    fit = (np.degrees(sg * np.radians(raw) + off) + 180) % 360 - 180
    # GNSS 높이(ENU 위쪽, make_replay_html와 같은 datum = 첫 유효 fix)
    rd = rosbag2_py.SequentialReader(); rd.open(rosbag2_py.StorageOptions(uri=os.environ['REC'] + '/bag', storage_id='sqlite3'), rosbag2_py.ConverterOptions('cdr', 'cdr'))
    rd.set_filter(rosbag2_py.StorageFilter(topics=['/gps/fix'])); FX = []
    while rd.has_next():
        tp, d, ts = rd.read_next(); m = deserialize_message(d, get_message('sensor_msgs/msg/NavSatFix'))
        FX.append([m.header.stamp.sec + m.header.stamp.nanosec * 1e-9, m.latitude, m.longitude, m.altitude, m.status.status])
    FX = np.array(sorted(FX))
    if len(FX) == len(t):
        vmask = np.isfinite(FX[:, 1]) & (FX[:, 4] >= 0) & (sol != 1); i0 = np.flatnonzero(vmask)[0]
        def ecef(la, lo, al):
            p_, l_ = np.radians(la), np.radians(lo); s_ = np.sin(p_); nn = 6378137.0 / np.sqrt(1 - 6.69437999014e-3 * s_ * s_)
            return np.c_[(nn + al) * np.cos(p_) * np.cos(l_), (nn + al) * np.cos(p_) * np.sin(l_), (nn * (1 - 6.69437999014e-3) + al) * s_]
        la0, lo0 = np.radians(FX[i0, 1]), np.radians(FX[i0, 2])
        up = np.array([np.cos(la0) * np.cos(lo0), np.cos(la0) * np.sin(lo0), np.sin(la0)])
        gu = (ecef(FX[:, 1], FX[:, 2], FX[:, 3]) - ecef(*FX[i0, 1:4])) @ up
    else:
        gu = np.full(len(t), np.nan)
    mag = dict(t=r(tb), bx=r(B[:, 0]), by=r(B[:, 1]), bz=r(B[:, 2]), norm=r(np.linalg.norm(B, axis=1)), raw=r(raw), fit=r(fit),
               note=f'부호 {"+" if sg > 0 else "−"}, 상수 {math.degrees(off):+.0f}° 맞춤(4 m 재생 융합 진행 방향 기준, 보기용)')
gt, gc = course(t[ok], e[ok], n[ok], step=2.0, vmin=0.5)
def read_z(d, t0):
    import glob, rosbag2_py
    from rclpy.serialization import deserialize_message
    from rosidl_runtime_py.utilities import get_message
    rd = rosbag2_py.SequentialReader(); rd.open(rosbag2_py.StorageOptions(uri=glob.glob(d + '/result_bag/*.mcap')[0], storage_id='mcap'), rosbag2_py.ConverterOptions('cdr', 'cdr'))
    ty = {x.name: x.type for x in rd.get_all_topics_and_types()}; rd.set_filter(rosbag2_py.StorageFilter(topics=['/fusion/global_odometry', '/basalt/odom']))
    Z = {'/fusion/global_odometry': [], '/basalt/odom': []}
    while rd.has_next():
        tp, b, _ = rd.read_next(); m = deserialize_message(b, get_message(ty[tp]))
        Z[tp].append([m.header.stamp.sec + m.header.stamp.nanosec * 1e-9 - t0, m.pose.pose.position.z])
    return [np.array(sorted(Z[k])) for k in ('/fusion/global_odometry', '/basalt/odom')]
for rr in runs:
    if rr[1]['_dir']:
        FZ, VZ = read_z(rr[1]['_dir'], base['t0']); ft_ = nan(rr[1]['f']['t']); vt_ = nan(rr[1]['v']['t'])
        rr[1]['f']['z'] = r(np.interp(ft_, FZ[:, 0], FZ[:, 1]))
        a0 = FZ[0, 0]  # VIO 높이는 융합 첫 출력 시각에 융합 높이와 같게 이동
        rr[1]['v']['z'] = r(np.interp(vt_, VZ[:, 0], VZ[:, 1]) - np.interp(a0, VZ[:, 0], VZ[:, 1]) + FZ[0, 1])
for rr in runs:
    a, b = course(rr[1]['f']['t'], rr[1]['f']['x'], rr[1]['f']['y']); rr[1]['course'] = dict(t=r(a), c=r(b))
out_runs = [dict(th=th, used=D['g']['used'], why=D['g']['why'], f=D['f'], v=D['v'], course=D['course'], label=D['_label']) for th, D in runs]
DATA = dict(title=title, t=r(t), e=r(e), n=r(n), sol=sol.tolist(), mis=r(mis),
            v=dict(t=base['v']['t'], x=base['v']['x'], y=base['v']['y']), runs=out_runs, img=base['img'], u=r(gu) if mag is not None else None, mag=mag, gcourse=dict(t=r(gt), c=r(gc)))
html = open(__file__.replace('make_gate_slider_html.py', 'gate_slider_template.html'), encoding='utf-8').read()
open(out, 'w', encoding='utf-8').write(html.replace('__TITLE__', title).replace('__DATA__', json.dumps(DATA, ensure_ascii=False)))
print('html', out, 'runs', [th for th, _ in runs], 'mis 계산', int(np.isfinite(mis).sum()))
