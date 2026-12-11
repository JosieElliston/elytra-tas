# aimed crossing pairs (xpair) by branch window: the best new flight against A and B (2026-12-11; one-off)
# a forced crossing pair (A -> B) and the best new flight each branch window made: lag behind A at the same place,
# speed, distance from A's path; and the top/side views around the crossover
import json, sys, numpy as np, matplotlib; matplotlib.use('Agg'); import matplotlib.pyplot as plt
D = '/Users/josie/programming_local/elytra-tas/solver/courses/academy/runs/beam/library/'
pool = []
for s in range(1, 6):
    f = sorted(json.load(open(D + f'lf64p8_s{s}.json'))['flights'], key=lambda q: q['value'])[:4]
    pool += f
vals0 = {round(q['value'], 4) for q in pool}
pairs = [(12, 2), (14, 6), (13, 1)]
wins = ['90_70', '70_50', '50_30', '30_10']
cols = ['#0072B2', '#009E73', '#CC79A7', '#D55E00']
def lag(A, X):
    out = []; k = 0
    for t, p in enumerate(A):
        d = np.linalg.norm(X[:, :3] - p[:3], axis=1); k = int(d.argmin()); k0 = min(k, len(X) - 2); sg = X[k0 + 1, :3] - X[k0, :3]
        f = float(np.clip(np.dot(p[:3] - X[k0, :3], sg) / max(np.dot(sg, sg), 1e-12), -1, 1)); out.append((k0 + f - t, d[k], np.linalg.norm(X[k0, 3:6])))
    return np.array(out)
fig, ax = plt.subplots(3, 3, figsize=(20, 13))
for r, (ai, bi) in enumerate(pairs):
    A = np.array(pool[ai]['x']); B = np.array(pool[bi]['x'])
    LB = lag(A, B)
    ok = LB[:, 1] < 1.0; x = int(np.argmax(np.where(ok, LB[:, 0], -9)))
    lo, hi = max(0, x - 110), min(len(A) - 1, x + 120)
    ts = np.arange(lo, hi)
    ax[r, 0].plot(ts, np.zeros_like(ts), c='k', lw=2, label=f'A #{ai} ({pool[ai]["value"]:.2f})')
    ax[r, 0].plot(ts, LB[lo:hi, 0], c='#E69F00', lw=2, label=f'B #{bi} ({pool[bi]["value"]:.2f}); cross predicted {pool[bi]["value"] - LB[x, 0]:.2f}')
    ax[r, 1].plot(ts, np.linalg.norm(A[lo:hi, 3:6], axis=1), c='k', lw=2); ax[r, 1].plot(ts, LB[lo:hi, 2], c='#E69F00', lw=2)
    ax[r, 2].plot(ts, LB[lo:hi, 1], c='#E69F00', lw=2)
    for w, c in zip(wins, cols):
        try: fl = json.load(open(D + f'xw_{ai}_{bi}_{w}.json'))['flights']
        except FileNotFoundError: continue
        new = sorted([q for q in fl if round(q['value'], 4) not in vals0], key=lambda q: q['value'])
        if not new: continue
        X = np.array(new[0]['x']); LX = lag(A, X)
        lab = f'branch {w.replace("_", "-")} before x: best new {new[0]["value"]:.2f}'
        ax[r, 0].plot(ts, LX[lo:hi, 0], c=c, lw=1.3, ls='--', label=lab)
        ax[r, 1].plot(ts, LX[lo:hi, 2], c=c, lw=1.3, ls='--'); ax[r, 2].plot(ts, LX[lo:hi, 1], c=c, lw=1.3, ls='--')
    for j in range(3): ax[r, j].axvline(x, c='#D55E00', lw=1, ls=':'); ax[r, j].grid(alpha=0.3); ax[r, j].set_xlabel("A's tick past t222 (nearest point)")
    ax[r, 0].set_title(f'pair {ai} -> {bi}, crossover x = t{x}: ticks behind A at the same place'); ax[r, 0].legend(fontsize=8)
    ax[r, 1].set_title('speed at the same place (b/t)'); ax[r, 2].set_title("distance from A's path (blocks)"); ax[r, 2].set_ylim(0, 4)
fig.suptitle('Aimed crossings on three pool pairs: what each branch window (ticks before the crossover) made, 6 rounds each', y=0.995)
fig.tight_layout(); fig.savefig('/Users/josie/programming_local/elytra-tas/solver/courses/academy/runs/beam/xwin_sweep.png', dpi=95); print('ok')
