"""2026-11-14 설정 조합 16개 재생 결과 비교 (노트북, 시각화용).
usage: python3 -I plot_matrix_vio.py RUNS_DIR INPUT_BAG_DIR
RUNS_DIR/<label>/{final.bin,counts.txt,cpu.txt} (Jetson extract_final.py 결과)."""
import json, sqlite3, struct, sys
from pathlib import Path
import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
plt.rcParams["font.family"] = "Noto Sans CJK JP"
CMP = Path("/home/user/Documents/ChatGPT/lig 프로젝트/관련자료/매퍼_재생비교_20261113")
ns = {}; exec((CMP / "compare.py").read_text().split("root = Path")[0], ns)
records, grid = ns["records"], ns["grid"]
root, inbag = Path(sys.argv[1]), Path(sys.argv[2])
DESC = {
 "L1_freeze_on": "기존 · 고정 켬", "L2_freeze_off": "기존 · 고정 끔",
 "T1_freeze_on_acc_on": "개선 · 고정 켬 · 누적 켬", "T2_freeze_on_acc_off": "개선 · 고정 켬 · 누적 끔",
 "T3_freeze_off_acc_on": "개선 · 고정 끔 · 누적 켬", "T4_freeze_off_acc_off": "개선 · 고정 끔 · 누적 끔",
 "T5_freeze_off_acc_on_keep": "개선 · 고정 끔 · 누적 · 실패시유지", "T6_freeze_on_acc_on_keep_known": "개선 · 고정·누적·유지·측정칸만",
 "T7_freeze_on_acc_on_seed_off": "개선 · T1 + 시작평지고정 끔", "T8_freeze_off_acc_on_keep_seed_off": "개선 · T5 + 시작평지고정 끔",
 "M1_freeze_off_step_on": "새 · 고정 끔 · 턱 켬", "M2_freeze_on_step_on": "새 · 고정 켬 · 턱 켬",
 "M3_freeze_on_keep_step_on": "새 · 고정 켬 · 보호 · 턱 켬", "M4_freeze_on_keep_step_off": "새 · 고정 켬 · 보호 · 턱 끔",
 "M5_freeze_off_step_off": "새 · 고정 끔 · 턱 끔", "M6_freeze_on_keep_step_on_noslide": "새 · M3 + 지난라벨 끔",
}
labels = [k for k in DESC if (root / k / "final.bin").exists()]

def al(p, n): return 4 + (((p - 4) + n - 1) // n) * n
def rstr(b, p):
    p = al(p, 4); n, = struct.unpack_from("<I", b, p); return b[p+4:p+4+n-1].decode(), p + 4 + n
def image(b):
    p = 4; sec, nsec = struct.unpack_from("<iI", b, p); p += 8
    _, p = rstr(b, p); p = al(p, 4); h, w = struct.unpack_from("<II", b, p); p += 8
    _, p = rstr(b, p); p += 1; p = al(p, 4); p += 4; p = al(p, 4); p += 4
    return sec * 10**9 + nsec, np.frombuffer(b, dtype="<f4", count=w * h, offset=p).reshape(h, w)

db = sqlite3.connect(next(inbag.glob("*.db3")))
tid = {n: i for i, n in db.execute("select id,name from topics")}
traj = []
for (b,) in db.execute("select data from messages where topic_id=? order by timestamp", (tid["/nomad/localization/odometry"],)):
    b = bytes(b); p = 4 + 8
    for _ in range(2):
        p = al(p, 4); n, = struct.unpack_from("<I", b, p); p += 4 + n
    p = al(p, 8); traj.append(struct.unpack_from("<2d", b, p))
traj = np.array(traj)
first_half = traj[: len(traj) // 2]

rows, finals = [], {}
for k in labels:
    occ = img = None
    for _t, topic, d in records(root / k / "final.bin"):
        if topic.endswith("/navigation_costmap"): occ = grid(d)
        elif topic.endswith("slope_deg"): img = image(d)
    st, (w, h, ox, oy), data = occ
    O = np.frombuffer(data, dtype=np.int8).reshape(h, w)
    _, s = img
    sw, sh = s.shape[1], s.shape[0]
    meas = np.isfinite(s) & (np.abs(s) > 1e-6); prior = np.isfinite(s) & (np.abs(s) <= 1e-6)
    # slope image shares the costmap geometry when sizes match
    ys, xs = np.nonzero(meas)
    px = ox + (xs + .5) * 0.125; py = oy + (ys + .5) * 0.125
    near = 0
    if len(px):
        dmin = np.min(np.hypot(px[:, None] - first_half[None, :, 0], py[:, None] - first_half[None, :, 1]), axis=1)
        near = int((dmin <= 1.0).sum())
    v = np.abs(s[meas])
    counts = dict(l.split() for l in (root / k / "counts.txt").read_text().split("\n") if l.strip())
    nmap = int(next((v_ for k_, v_ in counts.items() if k_.endswith("/navigation_costmap")), 0))
    cr = [l.split() for l in open(root / k / "cpu.txt") if l.strip()]
    bb = [(float(x), int(y)) for x, y in cr if y.isdigit()]
    rates = sorted((bb[i+1][1] - bb[i][1]) / 100 / (bb[i+1][0] - bb[i][0]) for i in range(len(bb) - 1))
    act = sorted(r for r in rates if r > 0.15)  # running part only (excludes start-up/shut-down idle)
    cpu_mean = sum(act) / len(act) if act else float("nan")
    rows.append(dict(label=k, desc=DESC[k], measured=int(meas.sum()), le5=int((v <= 5).sum()), ge20=int((v >= 20).sum()),
                     prior=int(prior.sum()), near_first_half=near, known=int((O >= 0).sum()), blocked=int((O >= 80).sum()),
                     maps=nmap, cpu_mean=round(cpu_mean, 2), cpu_max=round(rates[-1], 2)))
    finals[k] = (s, ox, oy, sw, sh)
(root / "summary.json").write_text(json.dumps(rows, ensure_ascii=False, indent=1))
print(f"{'설정':34s} {'측정경사':>6s} {'≤5°':>5s} {'≥20°':>5s} {'앞절반':>6s} {'평지가정':>6s} {'막힘':>5s} {'지도':>5s} {'CPU평균':>6s} {'CPU최대':>6s}")
for r in rows:
    print(f"{r['desc']:34s} {r['measured']:6d} {r['le5']:5d} {r['ge20']:5d} {r['near_first_half']:6d} {r['prior']:6d} {r['blocked']:5d} {r['maps']:5d} {r['cpu_mean']:6.2f} {r['cpu_max']:6.2f}")

cx, cy = traj[:, 0].mean(), traj[:, 1].mean(); half = max(np.ptp(traj[:, 0]), np.ptp(traj[:, 1])) / 2 + 3.5
cmap = plt.get_cmap("turbo").copy(); cmap.set_bad((0, 0, 0, 0))
cols = 4; n = len(labels); rws = (n + cols - 1) // cols
fig, axs = plt.subplots(rws, cols, figsize=(4.3 * cols, 4.4 * rws), squeeze=False)
for ax, r in zip(axs.flat, rows):
    s, ox, oy, sw, sh = finals[r["label"]]
    pr = np.where(np.isfinite(s) & (np.abs(s) <= 1e-6), .35, np.nan); me = np.where(np.isfinite(s) & (np.abs(s) > 1e-6), np.abs(s), np.nan)
    ext = [ox, ox + sw * .125, oy, oy + sh * .125]
    ax.imshow(pr, origin="lower", extent=ext, cmap="Greys", vmin=0, vmax=1, interpolation="nearest")
    im = ax.imshow(me, origin="lower", extent=ext, cmap=cmap, vmin=0, vmax=25, interpolation="nearest")
    ax.plot(traj[:, 0], traj[:, 1], "w-", lw=2.4); ax.plot(traj[:, 0], traj[:, 1], "k-", lw=.9); ax.plot(*traj[0], "go", ms=6); ax.plot(*traj[-1], "bs", ms=5)
    ax.set_xlim(cx - half, cx + half); ax.set_ylim(cy - half, cy + half); ax.set_aspect("equal"); ax.tick_params(labelsize=7)
    ax.set_title(f"{r['desc']}\n경사 {r['measured']}칸 (앞절반 {r['near_first_half']}) · 막힘 {r['blocked']} · CPU {r['cpu_mean']:.2f}", fontsize=8.5)
for ax in list(axs.flat)[n:]: ax.axis("off")
fig.colorbar(im, ax=axs, shrink=.5, label="측정한 |경사| [deg] (회색=시작 평지 가정 0°)")
fig.suptitle("수업공간 주행1 · 노트북 VIO 위치 · 설정 조합별 마지막 경사 지도 (검은 선=궤적, 초록=시작)", fontsize=12)
fig.savefig(root / "matrix_slope_maps.png", dpi=80, bbox_inches="tight")

fig, ax = plt.subplots(figsize=(12, 4.8))
x = np.arange(len(rows)); colors = ["#1f77b4" if r["label"][0] == "L" else "#ff7f0e" if r["label"][0] == "T" else "#2ca02c" for r in rows]
ax.bar(x, [r["cpu_mean"] for r in rows], color=colors)
ax.errorbar(x, [r["cpu_mean"] for r in rows], yerr=[[0]*len(rows), [r["cpu_max"] - r["cpu_mean"] for r in rows]], fmt="none", ecolor="k", capsize=3)
ax.set_xticks(x); ax.set_xticklabels([r["desc"] for r in rows], rotation=60, ha="right", fontsize=8)
ax.set_ylabel("CPU [코어] (평균, 막대 위 선=최대)"); ax.grid(axis="y", alpha=.3)
ax.set_title("설정 조합별 매퍼 CPU (Jetson, 파랑=기존, 주황=개선, 초록=새)")
fig.savefig(root / "matrix_cpu.png", dpi=90, bbox_inches="tight")
print(root / "matrix_slope_maps.png")
