# two flights where they disagree: top and side views, controls by tick and at the same place, speed, gap
# (2026-12-11). usage: pair_controls_plot.py LIB_A LIB_B T0 T1 OUT (each library's best flight; ticks past t222)
import json, sys, numpy as np, matplotlib; matplotlib.use('Agg'); import matplotlib.pyplot as plt
D = '/Users/josie/programming_local/elytra-tas/solver/courses/academy/runs/beam/library/'
best = lambda n: min(json.load(open(D + n + '.json'))['flights'], key=lambda f: f['value'])
na, nb, t0, t1, out = sys.argv[1], sys.argv[2], int(sys.argv[3]), int(sys.argv[4]), sys.argv[5]
FA, FB = best(na), best(nb)
XA, XB, UA, UB = (np.array(FA['x']), np.array(FB['x']), np.degrees(np.array(FA['u'])), np.degrees(np.array(FB['u'])))
CA, CB = '#0072B2', '#D55E00'
la, lb = f"{na} ({FA['value']:.2f})", f"{nb} ({FB['value']:.2f})"
# B at A's places: for each A tick, B's (fractional) tick at the nearest point on B's line
def at_place(t):
    p = XA[t, :3]; d = np.linalg.norm(XB[:, :3] - p, axis=1); k = int(d.argmin()); best_ = (1e9, k, 0.0)
    for j in (k - 1, k):
        if j < 0 or j >= len(XB) - 1: continue
        s = XB[j + 1, :3] - XB[j, :3]; f = float(np.clip(np.dot(p - XB[j, :3], s) / np.dot(s, s), 0, 1)); dd = np.linalg.norm(p - XB[j, :3] - f * s)
        if dd < best_[0]: best_ = (dd, j, f)
    return best_
ts = np.arange(max(t0 - 5, 1), min(t1 + 10, len(XA) - 2))
m = [at_place(t) for t in ts]
kb = np.array([j + f for _, j, f in m]); gap = np.array([d for d, _, _ in m])
fig, ax = plt.subplots(3, 2, figsize=(16, 14))
# top and side views in A's frame at t0: along its heading, sideways, up
h = XA[t0, 3:6].copy(); h[1] = 0; h /= np.linalg.norm(h); sd = np.array([-h[2], 0, h[0]]); o = XA[t0, :3]
for X, c, lab in [(XA, CA, la), (XB, CB, lb)]:
    P = X[ts[0]:ts[-1] + 2, :3] - o
    ax[0, 0].plot(P @ h, P @ sd, c=c, lw=1.8, label=lab); ax[0, 1].plot(P @ h, P[:, 1], c=c, lw=1.8)
    for t in range(ts[0] - ts[0] % 5, ts[-1] + 2, 5):
        q = X[t, :3] - o; ax[0, 0].plot(q @ h, q @ sd, 'o', c=c, ms=3); ax[0, 1].plot(q @ h, q[1], 'o', c=c, ms=3)
        if t % 10 == 0: ax[0, 0].annotate(str(t), (q @ h, q @ sd), fontsize=7, color=c)
ax[0, 0].set_title(f'top view, dots every 5 ticks (labels every 10)'); ax[0, 0].set_xlabel(f"along A's heading at t{t0} (blocks)"); ax[0, 0].set_ylabel('sideways'); ax[0, 0].legend()
ax[0, 1].set_title('side view'); ax[0, 1].set_xlabel(f"along A's heading at t{t0}"); ax[0, 1].set_ylabel('up')
for j, name in enumerate(['yaw', 'pitch']):
    a = ax[1, j]
    a.plot(ts, UA[ts, j], c=CA, lw=1.8, label=f'{la}, by tick'); a.plot(ts, UB[ts, j], c=CB, lw=1.2, ls=':', label=f'{lb}, same tick')
    ub = np.interp(kb, np.arange(len(UB)), UB[:, j]); a.plot(ts, ub, c=CB, lw=1.8, label=f'{lb}, same place')
    a.set_title(f'{name} (deg)'); a.set_xlabel("A's tick past t222"); a.legend(fontsize=8)
ax[2, 0].plot(ts, np.linalg.norm(XA[ts, 3:6], axis=1), c=CA, lw=1.8, label=la)
ax[2, 0].plot(ts, [np.linalg.norm(XB[j, 3:6] * (1 - f) + XB[j + 1, 3:6] * f) for _, j, f in m], c=CB, lw=1.8, label=f'{lb}, same place')
ax[2, 0].set_title('speed (b/t)'); ax[2, 0].set_xlabel("A's tick past t222"); ax[2, 0].legend(fontsize=8)
ax[2, 1].plot(ts, kb - ts, c='k', lw=1.8, label="B's ticks behind A at the same place")
ax[2, 1].plot(ts, gap, c='#009E73', lw=1.8, label='blocks apart (nearest point)')
ax[2, 1].set_title('lag and gap'); ax[2, 1].set_xlabel("A's tick past t222"); ax[2, 1].legend(fontsize=8)
for a in ax.flat: a.grid(alpha=0.3)
for a in list(ax[1]) + list(ax[2]): a.axvspan(t0, t1, color='0.92', zorder=-1)
fig.suptitle(f'{na} (A) and {nb} (B) where they disagree (shaded, ticks {t0}-{t1} past t222)', y=0.995)
fig.tight_layout(); fig.savefig(out, dpi=95); print('ok')
