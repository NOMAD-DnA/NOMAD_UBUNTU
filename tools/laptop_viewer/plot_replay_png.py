#!/usr/bin/env python3
"""make_replay_html.py가 만든 HTML의 데이터로 궤적 PNG를 그린다. 사용: plot_replay_png.py <html> <png> <제목> [메모]"""
import sys, json, re, numpy as np, matplotlib; matplotlib.use('Agg'); import matplotlib.pyplot as plt
plt.rcParams['font.family'] = 'Noto Sans CJK JP'; plt.rcParams['axes.unicode_minus'] = False
h, out, title = sys.argv[1:4]; note = sys.argv[4] if len(sys.argv) > 4 else ''
D = json.loads(re.search(r'const D=(\{.*?\});\n', open(h, encoding='utf-8').read(), re.S).group(1)); g = D['g']
f = lambda a: np.array([np.nan if x is None else x for x in a], float)
e, n = f(g['e']), f(g['n']); sol = np.array(g['sol']); used = np.array(g['used'], bool); ok = np.isfinite(e) & (sol != 1)
fig, ax = plt.subplots(figsize=(10, 9))
ax.plot(e[ok], n[ok], '-', c='purple', alpha=.2, lw=.8)
ax.plot(e[ok & ~used], n[ok & ~used], '.', c='0.6', ms=5, label=f'GNSS 안 씀 ({(ok & ~used).sum()}개)')
ax.plot(e[used], n[used], '.', c='purple', ms=6, label=f'GNSS 사용 ({used.sum()}개)')
ax.plot(f(D['v']['x']), f(D['v']['y']), c='red', lw=1.3, label='VIO (' + D['valign'] + ')')
if D['f']['t']:
    ax.plot(f(D['f']['x']), f(D['f']['y']), c='green', lw=2.2, label=f"융합 (첫 출력 {D['f']['t'][0]:.0f} s)")
ax.plot(e[ok][0], n[ok][0], 'o', c='w', mec='k', ms=10, label='GNSS 시작')
if note: ax.text(0.01, 0.01, note, transform=ax.transAxes, fontsize=11, color='green')
ax.set_aspect('equal'); ax.grid(alpha=.3); ax.legend(loc='upper right', fontsize=9); ax.set_xlabel('동쪽 (m)'); ax.set_ylabel('북쪽 (m)')
ax.set_title(title); fig.tight_layout(); fig.savefig(out, dpi=110); print('png', out)
