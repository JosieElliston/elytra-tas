# a library flight's turn: the 527's line, and the paths and pursuits seg rounds sampled there (`pathdump`), as
# offsets from the flight: sideways (+ toward the outside of the flight's turn) and up, by the flight's tick
# (2026-12-11). usage: wide_turn_plot.py LIB DUMPNAME ROUNDS T0 T1 OUT [LIB2: its best flight overlaid]
import json, sys, numpy as np, matplotlib; matplotlib.use('Agg'); import matplotlib.pyplot as plt
A = '/Users/josie/programming_local/elytra-tas/solver/courses/academy/'
lib, dn, nr, t0, t1, out = sys.argv[1], sys.argv[2], int(sys.argv[3]), int(sys.argv[4]), int(sys.argv[5]), sys.argv[6]
X = np.array(min(json.load(open(A + f'runs/beam/library/{lib}.json'))['flights'], key=lambda f: f['value'])['x'])
rows = [r for r in map(json.loads, open(A + 'runs/relax/f527_0.3.traj.jsonl')) if 'state' in r and 't' in r]
R = np.array([r['state']['position'] + r['state']['delta_movement'] for r in rows])[295:]  # R[i] = 527 tick 222+i
lo, hi = max(t0 - 222 - 30, 4), min(t1 - 222 + 40, len(X) - 4)
# the flight's turn side at each tick: + outside (away from the turn's center), in the horizontal plane
def frame(i):
    v0, v1 = X[i - 3, 3:6].copy(), X[i + 3, 3:6].copy(); v0[1] = v1[1] = 0
    turn = np.arctan2(v0[0] * v1[2] - v0[2] * v1[0], v0 @ v1)
    h = X[i, 3:6].copy(); h[1] = 0; h /= np.linalg.norm(h)
    out_dir = np.array([h[2], 0, -h[0]]) * (-np.sign(turn) if turn != 0 else 1)
    return h, out_dir
F = {i: frame(i) for i in range(3, len(X) - 3)}
def offsets(P):
    res = []
    for p in P:
        d = np.linalg.norm(X[lo:hi, :3] - p[:3], axis=1); i = lo + int(d.argmin())
        if i <= lo or i >= hi - 1: continue
        h, o = F[i]; dp = p[:3] - X[i, :3]; v = X[i, 3:6]; sp = np.linalg.norm(v); vh = v / sp
        n = np.cross(o, vh); n = n * np.sign(n[1])  # perpendicular to the velocity and the sideways, upward
        res.append((i + 222 + (dp @ vh) / sp, dp @ o, dp @ n, (np.linalg.norm(p[3:6]) - sp) if len(p) >= 6 else np.nan))
    return np.array(res)
fig, ax = plt.subplots(3, 1, figsize=(13, 13), sharex=True)
ref = None
npath = npur = 0; pur = []
for it in range(nr):
    for e in json.load(open(A + f'runs/beam/plots/paths_{dn}_{it}.json'))['items']:
        if 'points' in e:
            o = offsets(np.array(e['points'])); npath += 1
            if len(o): ax[0].plot(o[:, 0], o[:, 1], c='#56B4E9', lw=0.6, alpha=0.5); ax[1].plot(o[:, 0], o[:, 2], c='#56B4E9', lw=0.6, alpha=0.5)
        elif 'x' in e:
            o = offsets(np.array(e['x'])); npur += 1
            if len(o): ax[0].plot(o[:, 0], o[:, 1], c='#E69F00', lw=0.6, alpha=0.4); ax[1].plot(o[:, 0], o[:, 2], c='#E69F00', lw=0.6, alpha=0.4); pur.append(o)
o = offsets(R[lo:hi])
ax[0].plot(o[:, 0], o[:, 1], c='k', lw=2.2, label='the 527'); ax[1].plot(o[:, 0], o[:, 2], c='k', lw=2.2); ax[2].plot(o[:, 0], o[:, 3], c='k', lw=2.2)
# pursuits that keep within `tol` of the 527's line through the shaded turn: their speed against the flight's
tol = 0.35
on = 0
for q in pur:
    m = (q[:, 0] >= t0) & (q[:, 0] <= t1)
    if m.sum() < (t1 - t0) * 0.8: continue
    r1 = np.interp(q[m, 0], o[:, 0], o[:, 1]); r2 = np.interp(q[m, 0], o[:, 0], o[:, 2])
    if np.max(np.hypot(q[m, 1] - r1, q[m, 2] - r2)) <= tol:
        on += 1; ax[2].plot(q[:, 0], q[:, 3], c='#009E73', lw=0.9, alpha=0.7)
ax[2].plot([], [], c='#009E73', label=f'pursuits within {tol} of the 527 through the turn ({on})'); ax[2].plot([], [], c='k', label='the 527')
ax[2].set_ylabel("speed less the flight's (b/t)"); ax[2].set_ylim(-0.4, 0.3); ax[2].legend(fontsize=9, loc='lower left')
print('on the 527 line:', on)
# optional: another library's best flight, overlaid
if len(sys.argv) > 7:
    Y = min(json.load(open(A + f'runs/beam/library/{sys.argv[7]}.json'))['flights'], key=lambda f: f['value'])
    o = offsets(np.array(Y['x'])[lo:hi])
    for j, a in enumerate(ax): a.plot(o[:, 0], o[:, j + 1], c='#CC79A7', lw=2.2, ls='--', label=f"{sys.argv[7]}'s best ({Y['value']:.2f})" if j == 0 else None)
    ax[0].legend(fontsize=9, loc='upper left')
ax[0].plot([], [], c='#56B4E9', label=f'voxel paths ({npath})'); ax[0].plot([], [], c='#E69F00', label=f'pursuits of them ({npur})')
for a in ax: a.axhline(0, c='#D55E00', lw=1.2); a.axvspan(t0, t1, color='0.9', zorder=-1); a.grid(alpha=0.3)
for a in ax[:2]: a.set_ylim(-3, 3)
ax[0].set_ylabel('sideways from the flight (blocks, + outside its turn)'); ax[1].set_ylabel('up from the flight, across its velocity (blocks)')
ax[2].set_xlabel("the flight's tick at the same place (527 ticks)"); ax[0].legend(fontsize=9, loc='upper left')
ax[0].set_title(f'{lib} (red, 0) through the turn at t{t0}-{t1} (shaded): the 527 and what {nr} seg rounds sampled')
fig.tight_layout(); fig.savefig(out, dpi=100); print('ok', npath, npur)
