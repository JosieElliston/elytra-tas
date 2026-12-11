# per config (5 seeds at r60): mean best, cross-seed distance between best flights, per-cell loss to REF:
# median run's total, the least-per-cell sum over the 5 (what joining them could get), correlation across seeds
import json, sys, itertools, numpy as np
D = 'courses/academy/runs/beam/library/'
ref = 'g2p_s1'
R = np.array(min(json.load(open(D + ref + '.json'))['flights'], key=lambda f: f['value'])['x'])[:, :3]
cells = {}
for t, p in enumerate(R): cells.setdefault(tuple((p // 12.0).astype(int)), t)
bt = sorted(cells.values()) + [len(R)]
def lag(P):
    out = []
    for t, p in enumerate(P):
        d = np.linalg.norm(R - p, axis=1); k = int(d.argmin()); k0 = min(k, len(R) - 2); sg = R[k0 + 1] - R[k0]
        f = float(np.clip(np.dot(p - R[k0], sg) / np.dot(sg, sg), -1, 1)); out.append((k0 + f, t - (k0 + f)))
    return np.array(out)
def dist(A, B):
    return np.concatenate([[np.linalg.norm(B - a, axis=1).min() for a in A[::2]], [np.linalg.norm(A - x, axis=1).min() for x in B[::2]]]).mean()
for c in sys.argv[1].split(','):
    F = [min(json.load(open(D + f'{c}_s{s}_r60.json'))['flights'], key=lambda f: f['value']) for s in range(1, 6)]
    P = [np.array(f['x'])[:, :3] for f in F]
    L = []
    for p in P:
        a = lag(p); row = []
        for k in range(len(bt) - 1):
            m = (a[:, 0] >= bt[k]) & (a[:, 0] < bt[k + 1]); row.append(a[m, 1][-1] - a[m, 1][0] if m.sum() >= 2 else 0.0)
        L.append(row)
    L = np.array(L); cc = np.corrcoef(L)[np.triu_indices(5, 1)]
    print(f'{c}: best {np.mean([f["value"] for f in F]):.2f} mean ({min(f["value"] for f in F):.2f} min); seeds apart {np.mean([dist(P[i], P[j]) for i, j in itertools.combinations(range(5), 2)]):.2f} blocks; '
          f'lost to {ref}: runs {np.median(L.sum(1)):.1f} median, least per cell over the 5 summed {L.min(0).clip(0).sum():.2f}; loss correlation {cc.mean():.2f}')
