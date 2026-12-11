# distance between flights within a library (top K, all pairs) and across libraries (top K of each, pairs from
# different libraries): mean of each state's distance to the other flight's nearest point, both ways
import json, sys, itertools, numpy as np
from scipy.spatial import cKDTree
D = 'courses/academy/runs/beam/library/'
def top(n, k):
    f = sorted(json.load(open(D + n + '.json'))['flights'], key=lambda q: q['value'])[:k]
    return [np.array(q['x'])[::2, :3] for q in f]
def d(A, B, TA, TB): return 0.5 * (TB.query(A)[0].mean() + TA.query(B)[0].mean())
for c in sys.argv[1].split(','):
    L = [top(f'{c}_s{s}', 64) for s in range(1, 6)]
    T = [[cKDTree(f) for f in l] for l in L]
    out = [f'{c} (sizes {[len(l) for l in L]}):']
    w = []
    for k in (64, 16, 8, 4):
        v = [d(L[i][a], L[i][b], T[i][a], T[i][b]) for i in range(5) for a, b in itertools.combinations(range(min(k, len(L[i]))), 2)]
        w.append(f'{k}: {np.mean(v):.2f}')
    out.append('within ' + ', '.join(w))
    a = []
    for k in (64, 16, 8, 4, 2, 1):
        v = [d(L[i][x], L[j][y], T[i][x], T[j][y]) for i, j in itertools.combinations(range(5), 2) for x in range(min(k, len(L[i]))) for y in range(min(k, len(L[j])))]
        a.append(f'{k}: {np.mean(v):.2f}')
    out.append('| across ' + ', '.join(a))
    print(' '.join(out), flush=True)
