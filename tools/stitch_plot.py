# lag behind a flight at the same place, for stitched flights (beam full ... seg 1 stitch S T sdump NAME); one-off for the 2026-12-10 ablation
import json, numpy as np, matplotlib; matplotlib.use('Agg'); import matplotlib.pyplot as plt
D='/Users/josie/programming_local/elytra-tas/solver/courses/academy/runs/beam/library/'
def best(n, k=0): return sorted(json.load(open(D+n+'.json'))['flights'], key=lambda f: f['value'])[k]
ref = best('g2p_s1'); R = np.array(ref['x'])[:, :3]
def lag(f):
    X = np.array(f['x'])[:, :3]; tau, lg, dist = [], [], []
    for t, p in enumerate(X):
        d = np.linalg.norm(R - p, axis=1); k = int(d.argmin())
        # fractional tick along the 307's path: project onto its neighboring segment
        k0 = min(max(k, 0), len(R) - 2); s = R[k0 + 1] - R[k0]; a = np.clip(np.dot(p - R[k0], s) / np.dot(s, s), -1, 2)
        q = k0 + a; tau.append(q); lg.append(t - q); dist.append(d[k])
    return np.array(tau), np.array(lg), np.array(dist)
F = [('the 307.05 (g2p_s1): p16k_s3 start, new middle, rtc20_s6 finish', ref, '#000000', '-', 2.2),
     ("rtc20_s6's best alone (310.05)", best('rtc20_s6'), '#E69F00', '-', 1.6),
     ("p16k_s3's best alone (310.33)", best('p16k_s3'), '#0072B2', '-', 1.6),
     ("A: the 307's start+middle cut, onto p16k_s3's finish (%.2f)" % best('stA')['value'], best('stA'), '#56B4E9', '--', 1.8),
     ("B: rtc20_s6's start, onto the 307's middle+finish (%.2f)" % best('stB')['value'], best('stB'), '#D55E00', '--', 1.8),
     ("C: p16k_s3's start, onto the 307's middle+finish (%.2f)" % best('stC')['value'], best('stC'), '#009E73', ':', 2.2)]
fig, ax = plt.subplots(3, 1, figsize=(13, 11), sharex=True, gridspec_kw={'height_ratios': [3, 2, 2]})
for name, f, c, ls, lw in F:
    tau, lg, dist = lag(f)
    ok = dist < 4
    ax[0].plot(tau[ok], lg[ok], c, ls=ls, lw=lw, label=name)
    ax[1].plot(tau, dist, c, ls=ls, lw=lw)
    X = np.array(f['x'])
    sp = np.linalg.norm(X[:, 3:6], axis=1)
    ax[2].plot(tau, sp, c, ls=ls, lw=lw)
for a in ax:
    for lo, hi, lab in [(2, 35, 'p16k_s3 start'), (43, 98, 'new middle'), (98, 310, 'rtc20_s6 finish')]:
        a.axvspan(lo, hi, color={'p16k_s3 start': '#0072B2', 'new middle': '#999999', 'rtc20_s6 finish': '#E69F00'}[lab], alpha=0.06, lw=0)
    a.grid(alpha=0.3)
for lo, hi, lab in [(2, 35, 'p16k_s3 start'), (43, 98, 'new middle'), (98, 310, 'rtc20_s6 finish')]:
    ax[0].text((lo + hi) / 2, 1.02, lab, transform=ax[0].get_xaxis_transform(), ha='center', fontsize=9, color='#555555')
ax[0].set_ylabel("ticks behind the 307.05\nat the same place (+ = slower)"); ax[0].axhline(0, c='k', lw=0.6)
ax[0].set_ylim(-1.5, 6); ax[0].legend(fontsize=8.5, loc='upper left')
ax[1].set_ylabel("distance from the\n307.05's path (blocks)"); ax[1].set_ylim(0, 4)
ax[2].set_ylabel('speed (b/t)'); ax[2].set_xlabel("the 307.05's tick past t222 (nearest point on its path)")
fig.suptitle("Stitch ablation: which part of the 307.05 needed which library (lag drawn where within 4 blocks of its path)", y=0.995)
fig.tight_layout(); fig.savefig('/Users/josie/programming_local/elytra-tas/solver/courses/academy/runs/beam/stitch_ablation.png', dpi=110)
print('ok')
