# how the rounds move a library: arrows from each state of checkpoint A's best K flights to the nearest point of
# checkpoint B's best K, bucketed by world-space cell (CELL blocks) and the cells put in course order by a reference
# flight's tick. Also each seed's time lost per bucket against the reference (lag at the same place), and how that
# loss correlates across seeds.  usage: movement.py NAME SEEDS ROUNDS REF
import json, sys, numpy as np
D = 'courses/academy/runs/beam/library/'
name, seeds, rounds, ref = sys.argv[1], sys.argv[2].split(','), [int(r) for r in sys.argv[3].split(',')], sys.argv[4]
K, CELL = 5, 12.0
def top(n, k=K):
    f = sorted(json.load(open(D + n + '.json'))['flights'], key=lambda f: f['value'])[:k]
    return [np.array(q['x'])[:, :3] for q in f], [q['value'] for q in f]
R = top(ref, 1)[0][0]
def rtick(P):  # each point's nearest tick on the reference
    return np.array([np.linalg.norm(R - p, axis=1).argmin() for p in P])
# buckets: world cells of the reference's states, ordered by the reference's first tick in each
cells = {}
for t, p in enumerate(R):
    c = tuple((p // CELL).astype(int)); cells.setdefault(c, t)
order = sorted(cells, key=cells.get)
idx = {c: i for i, c in enumerate(order)}
NB = len(order)
def bucket(P):
    out = []
    for p in P:
        c = tuple((p // CELL).astype(int))
        if c in idx: out.append(idx[c])
        else:  # nearest reference state's cell
            out.append(idx[tuple((R[np.linalg.norm(R - p, axis=1).argmin()] // CELL).astype(int))])
    return np.array(out)
print(f'{name}: {NB} cells of {CELL} blocks along {ref} (ticks {[cells[c] for c in order]})')
mov = np.zeros((len(seeds), len(rounds) - 1, NB)); cnt = np.zeros_like(mov)
best = np.zeros((len(seeds), len(rounds)))
for si, s in enumerate(seeds):
    libs = [top(f'{name}_s{s}_r{r}') for r in rounds]
    for ri in range(len(rounds)):
        best[si, ri] = libs[ri][1][0]
    for ri in range(len(rounds) - 1):
        A = np.concatenate(libs[ri][0]); B = np.concatenate(libs[ri + 1][0])
        d = np.array([np.linalg.norm(B - a, axis=1).min() for a in A]); b = bucket(A)
        for k in range(NB):
            m = b == k
            if m.any(): mov[si, ri, k] = d[m].mean(); cnt[si, ri, k] = m.sum()
print('best by checkpoint (rows seeds):'); print(np.round(best, 2))
print('mean arrow (blocks) by transition, all cells:', np.round(mov.mean(axis=(0, 2)), 3))
print('mean arrow by cell (course order) per transition, seeds averaged; columns are cells:')
print('  cell first ticks:', ' '.join(f'{cells[c]:5d}' for c in order))
for ri in range(len(rounds) - 1):
    print(f'  r{rounds[ri]:2d}->r{rounds[ri+1]:2d}:      ', ' '.join(f'{v:5.2f}' for v in mov[:, ri].mean(0)))
# time lost per cell at the last checkpoint, against the reference: lag at the same place, its rise across each cell
def lag(P):
    out = []
    for t, p in enumerate(P):
        d = np.linalg.norm(R - p, axis=1); k = int(d.argmin()); k0 = min(k, len(R) - 2); sg = R[k0 + 1] - R[k0]
        f = float(np.clip(np.dot(p - R[k0], sg) / np.dot(sg, sg), -1, 1)); out.append((k0 + f, t - (k0 + f)))
    return np.array(out)
loss = np.zeros((len(seeds), NB))
for si, s in enumerate(seeds):
    P = top(f'{name}_s{s}_r{rounds[-1]}', 1)[0][0]; L = lag(P)
    bt = np.array([cells[c] for c in order] + [len(R)])
    for k in range(NB):
        m = (L[:, 0] >= bt[k]) & (L[:, 0] < bt[k + 1])
        if m.sum() >= 2: loss[si, k] = L[m, 1][-1] - L[m, 1][0]
print(f'ticks lost to {ref} across each cell at r{rounds[-1]} (rows seeds):')
for si, s in enumerate(seeds): print(f'  s{s}:', ' '.join(f'{v:5.1f}' for v in loss[si]))
c = np.corrcoef(loss); iu = np.triu_indices(len(seeds), 1)
print(f'cross-seed correlation of per-cell loss: mean {c[iu].mean():.2f} (pairs {np.round(c[iu], 2)})')
tot = loss.sum(1); bestcell = loss.min(0).sum()
print(f'total lost per seed {np.round(tot, 1)}; best seed {tot.min():.1f}; best of each cell across seeds {bestcell:.1f}')
