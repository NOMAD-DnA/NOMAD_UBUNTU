#!/usr/bin/env python3
"""녹화 1개 + 노트북 재생 결과로 시간대별 확인용 HTML을 만든다 (노트북 시각화 전용).
사용: python3 make_replay_html.py <녹화폴더> <재생폴더> <single|rtk> <출력.html> [제목]
"""
import sys, glob, json, math, base64
import numpy as np, cv2, rosbag2_py
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message

rec, rep, mode, out = sys.argv[1:5]
title = sys.argv[5] if len(sys.argv) > 5 else rec.rstrip('/').split('/')[-1]
SOL = {0: 'UNKNOWN', 1: 'NO_FIX', 2: 'SINGLE', 3: 'DGNSS', 4: 'RTK_FLOAT', 5: 'RTK_FIXED'}


def reader(uri, sid, topics):
    r = rosbag2_py.SequentialReader()
    r.open(rosbag2_py.StorageOptions(uri=uri, storage_id=sid), rosbag2_py.ConverterOptions('cdr', 'cdr'))
    ty = {t.name: t.type for t in r.get_all_topics_and_types()}
    r.set_filter(rosbag2_py.StorageFilter(topics=topics))
    while r.has_next():
        tp, d, ts = r.read_next()
        yield tp, deserialize_message(d, get_message(ty[tp])), ts * 1e-9


st = lambda h: h.stamp.sec + h.stamp.nanosec * 1e-9

# ---- 원본 녹화: GNSS, 품질, 컬러 사진(2 s마다)
fix, qual, imgs = [], [], []
last_img = -1e9
for tp, m, ts in reader(rec + '/bag', 'sqlite3', ['/gps/fix', '/gps/quality', '/oak/color/image/compressed']):
    if tp == '/gps/fix':
        c = m.position_covariance
        h = math.sqrt(max(c[0], c[4])) if m.position_covariance_type and c[0] > 0 else float('nan')
        fix.append([st(m.header), m.latitude, m.longitude, m.altitude, h, m.status.status])
    elif tp == '/gps/quality':
        qual.append([st(m.header), m.solution_type, m.satellites_used, m.pdop, m.correction_age_s])
    elif ts - last_img >= 2.0:
        im = cv2.imdecode(np.frombuffer(bytes(m.data), np.uint8), cv2.IMREAD_COLOR)
        if im is None:
            continue
        im = cv2.resize(im, (360, int(im.shape[0] * 360 / im.shape[1])))
        ok, b = cv2.imencode('.jpg', im, [cv2.IMWRITE_JPEG_QUALITY, 60])
        imgs.append([st(m.header), base64.b64encode(b.tobytes()).decode()])
        last_img = ts
fix = np.array(sorted(fix)); qual = np.array(sorted(qual))
T0 = fix[0, 0]

# 각 fix의 해 종류: 같은 시각 품질(±0.5 s)
sol = np.zeros(len(fix), int); sats = np.zeros(len(fix), int)
for i, t in enumerate(fix[:, 0]):
    j = np.argmin(np.abs(qual[:, 0] - t))
    if abs(qual[j, 0] - t) <= 0.5:
        sol[i] = int(qual[j, 1]); sats[i] = int(qual[j, 2])

# ---- 재생 결과: VIO, 융합, 융합 상태
F, V, S = [], [], []
for tp, m, ts in reader(glob.glob(rep + '/result_bag/*.mcap')[0], 'mcap',
                        ['/fusion/global_odometry', '/basalt/odom', '/fusion/status']):
    if tp == '/fusion/status':
        for s in m.status:
            kv = {k.key: k.value for k in s.values}
            if 'gnss_gate_blocked' in kv:
                simple = kv.get('windowxy_simple_mode') in ('true', '1', 'True')
                rej = int(kv.get('windowxy_simple_rejected', 0) or 0) + int(kv.get('windowxy_simple_noref', 0) or 0)
                S.append([st(m.header), kv['gnss_gate_blocked'] in ('true', '1', 'True'),
                          kv.get('gnss_gate_reason', kv.get('last_reason', '')), simple, rej])
    else:
        p = m.pose.pose.position
        (F if tp[1] == 'f' else V).append([st(m.header), p.x, p.y])
F = np.array(sorted(F)); V = np.array(sorted(V)); S.sort(key=lambda x: x[0])
ss = np.array([x[0] for x in S])

# 사용/거름: 게이트 차단(바로 다음 상태) + RTK 모드에서는 RTK_FIXED만
blk = np.array([S[min(np.searchsorted(ss, t), len(S) - 1)][1] for t in fix[:, 0]]) if S else np.zeros(len(fix), bool)
# 새 방식(windowxy_simple_mode): 예전 거르기 상태는 꺼져 있으므로, fix 직전·직후 상태 사이에 탈락 개수가 늘었으면 탈락으로 판정
SIMPLE = bool(S) and any(x[3] for x in S)
if SIMPLE:
    rj = np.array([x[4] for x in S])
    for i, t in enumerate(fix[:, 0]):
        a = max(np.searchsorted(ss, t) - 1, 0); b = min(np.searchsorted(ss, t + 0.4), len(S) - 1)
        blk[i] = rj[b] > rj[a]
valid = np.isfinite(fix[:, 1]) & (fix[:, 5] >= 0) & (sol != 1)
used = valid & ~blk
if mode == 'rtk':
    used &= sol == 5
# 융합 위치에 반영되는 것은 정렬(첫 출력) 이후만
used &= fix[:, 0] >= (F[0, 0] if len(F) else np.inf) if len(F) else False

# ---- ENU: 융합기 datum = 처음 사용된 fix (RTK 모드는 첫 RTK_FIXED)
def ecef(la, lo, al):
    p, l = np.radians(la), np.radians(lo); s = np.sin(p)
    n = 6378137.0 / np.sqrt(1 - 6.69437999014e-3 * s * s)
    return np.c_[(n + al) * np.cos(p) * np.cos(l), (n + al) * np.cos(p) * np.sin(l), (n * (1 - 6.69437999014e-3) + al) * s]
cand = np.flatnonzero(valid & ((sol == 5) if mode == 'rtk' else True))
first = cand[0] if len(cand) else np.flatnonzero(valid)[0]  # RTK_FIXED가 하나도 없으면 첫 유효 fix 기준
la0, lo0 = np.radians(fix[first, 1]), np.radians(fix[first, 2])
Rm = np.array([[-np.sin(lo0), np.cos(lo0), 0],
               [-np.sin(la0) * np.cos(lo0), -np.sin(la0) * np.sin(lo0), np.cos(la0)]])
G = (Rm @ (ecef(fix[:, 1], fix[:, 2], fix[:, 3]) - ecef(*fix[first, 1:4])).T).T  # E,N

# ---- VIO를 융합 궤적에 회전·이동 1회 맞춤 (첫 출력 후 60 s 구간). 융합 출력이 없으면 GNSS 전체에 맞춤
Vxy = V[:, 1:3].copy(); valign = 'VIO 원좌표(맞춤 없음)'
def fit(a, b):
    ca, cb = a.mean(0), b.mean(0); a, b = a - ca, b - cb
    th = math.atan2((a[:, 0] * b[:, 1] - a[:, 1] * b[:, 0]).sum(), (a * b).sum())
    R = np.array([[math.cos(th), -math.sin(th)], [math.sin(th), math.cos(th)]])
    return lambda X: (R @ (X - ca).T).T + cb
if len(F) <= 10:
    gm = valid & np.isfinite(G[:, 0])
    Vi = np.c_[np.interp(fix[gm, 0], V[:, 0], V[:, 1], left=np.nan, right=np.nan), np.interp(fix[gm, 0], V[:, 0], V[:, 2], left=np.nan, right=np.nan)]
    ok = np.isfinite(Vi[:, 0])
    if ok.sum() > 20:
        Vxy = fit(Vi[ok], G[gm][ok, :2])(V[:, 1:3]); valign = f'융합 출력 없음 → VIO를 GNSS 전체({ok.sum()}개)에 회전·이동 1회 맞춤(분석용)'
if len(F) > 10:
    a0 = F[0, 0]; m = (V[:, 0] >= a0) & (V[:, 0] <= a0 + 60)
    if m.sum() > 20:
        Fi = np.c_[np.interp(V[m, 0], F[:, 0], F[:, 1]), np.interp(V[m, 0], F[:, 0], F[:, 2])]
        a = V[m, 1:3] - V[m, 1:3].mean(0); b = Fi - Fi.mean(0)
        th = math.atan2((a[:, 0] * b[:, 1] - a[:, 1] * b[:, 0]).sum(), (a * b).sum())
        R = np.array([[math.cos(th), -math.sin(th)], [math.sin(th), math.cos(th)]])
        Vxy = (R @ (V[:, 1:3] - V[m, 1:3].mean(0)).T).T + Fi.mean(0); valign = 'VIO를 융합 첫 출력 후 60 s에 회전·이동 1회 맞춤'


def at(T, X, t):
    return np.c_[np.interp(t, T, X[:, 0], left=np.nan, right=np.nan), np.interp(t, T, X[:, 1], left=np.nan, right=np.nan)]

ft = fix[:, 0]
dV = np.linalg.norm(at(V[:, 0], Vxy, ft) - G[:, :2], axis=1)
dF = np.linalg.norm(at(F[:, 0], F[:, 1:3], ft) - G[:, :2], axis=1) if len(F) else np.full(len(ft), np.nan)

r = lambda x, k=2: [None if not np.isfinite(v) else round(float(v), k) for v in x]
dec = lambda T, X, step: (T[::step], X[::step])
vt, vx = dec(V[:, 0], Vxy, max(1, len(V) // 3000))
ftt, fx = dec(F[:, 0], F[:, 1:3], max(1, len(F) // 3000)) if len(F) else (np.array([]), np.zeros((0, 2)))
t_out = F[0, 0] if len(F) else np.inf
GR = {'hAcc above limit': 'hAcc가 기준보다 큼', 'GNSS/VIO displacement mismatch': '10 s 이동량이 VIO와 다름(속도 차이)',
      'GNSS moving while vehicle stationary': '차가 서 있는데 GNSS가 움직임', 'GNSS gap: rejoin only after VIO-consistent fixes': 'GNSS 끊김 후 확인 중'}
def why(i):
    if used[i]: return ''
    if sol[i] == 1 or not valid[i]: return 'NO_FIX'
    if mode == 'rtk' and sol[i] != 5: return 'RTK_FIXED 아님'
    if blk[i]: return '탈락: 10초 이동 오차가 상한 초과(또는 비교 기준 없음)' if SIMPLE else '거르기: ' + GR.get(rsn[i], rsn[i])
    if fix[i, 0] < t_out: return '방향 정렬 전(융합 출력 없음)'
    return '기타'
rsn = [S[min(np.searchsorted(ss, t), len(S) - 1)][2] if S else '' for t in ft]
whys = [why(i) for i in range(len(fix))]
D = dict(title=title, mode=mode, t0=float(T0), valign=valign,
         g=dict(t=r(ft - T0), e=r(G[:, 0]), n=r(G[:, 1]), h=r(fix[:, 4]), sol=sol.tolist(), sats=sats.tolist(),
                used=used.astype(int).tolist(), blk=blk.astype(int).tolist(), dv=r(dV), df=r(dF), why=whys),
         v=dict(t=r(vt - T0), x=r(vx[:, 0]), y=r(vx[:, 1])),
         f=dict(t=r(ftt - T0), x=r(fx[:, 0]), y=r(fx[:, 1])),
         img=dict(t=[round(x[0] - T0, 2) for x in imgs], d=[x[1] for x in imgs]),
         sol_names=SOL)
cnt = {SOL[k]: int((sol == k).sum()) for k in SOL if (sol == k).any()}
print('fix', len(fix), 'used', int(used.sum()), 'blocked', int(blk.sum()), 'sol', cnt,
      'VIO', len(V), 'fused', len(F), 'first_out_s', round(F[0, 0] - T0, 1) if len(F) else None, 'img', len(imgs))
print(valign)
if used.any(): print('fused-GNSS(사용 fix) 중앙', round(float(np.nanmedian(dF[used])), 2), 'VIO-GNSS(사용 fix) 중앙', round(float(np.nanmedian(dV[used])), 2))

html = open(__file__.replace('make_replay_html.py', 'replay_view_template.html'), encoding='utf-8').read()
open(out, 'w', encoding='utf-8').write(html.replace('__TITLE__', title).replace('__DATA__', json.dumps(D, ensure_ascii=False)))
print('html', out)
