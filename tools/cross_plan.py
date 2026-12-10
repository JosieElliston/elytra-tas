# predicted two-library crosses from lag at the same place: A to tick x, then B on (see beam.rs results, 2026-12-10)
# usage: python3 tools/cross_plan.py LIB1,LIB2,... [A>B,...]
# for each ordered pair of libraries (A, B): A's best flight to tick x, then B's best on from the same place.
# lag L(x) = B's tick at its nearest point to A's state x, minus x; the cross takes B's time minus L(x).
# predicted best cross = min over x (where the two are within `near` blocks) of valueB - L(x); window before x
import json, sys, itertools, numpy as np
D = '/Users/josie/programming_local/elytra-tas/solver/courses/academy/runs/beam/library/'
libs = sys.argv[1].split(',')
near = 1.0
B = {}
for n in libs:
    f = min(json.load(open(D + n + '.json'))['flights'], key=lambda f: f['value'])
    B[n] = (f['value'], np.array(f['x'])[:, :3])
def lagcurve(A, Bx):
    out = []
    for t, p in enumerate(A):
        d = np.linalg.norm(Bx - p, axis=1); k = int(d.argmin())
        k0 = min(k, len(Bx) - 2); s = Bx[k0 + 1] - Bx[k0]
        a = np.clip(np.dot(p - Bx[k0], s) / np.dot(s, s), -1, 2)
        out.append((k0 + a - t, d[k]))
    return np.array(out)
rows = []
for a, b in itertools.permutations(libs, 2):
    va, A = B[a]; vb, Bx = B[b]
    L = lagcurve(A, Bx)
    ok = np.where(L[:, 1] < near)[0]; ok = ok[(ok > 10) & (ok < len(A) - 10)]
    if len(ok) == 0: continue
    x = ok[np.argmax(L[ok, 0])]
    # earliest tick within 0.1 of the max: the join as soon as the lead is had
    x = ok[np.argmax(L[ok, 0] >= L[x, 0] - 0.1)]
    cross = vb - L[x, 0]
    rows.append((cross - min(va, vb), a, b, va, vb, int(x), L[x, 0], cross))
rows.sort()
for g, a, b, va, vb, x, l, c in [r for r in rows if len(sys.argv) < 3 or (r[1], r[2]) in [tuple(p.split(">")) for p in sys.argv[2].split(",")]][:15]:
    print(f'{a} ({va:.2f}) to t{x}, then {b} ({vb:.2f}): {b} {l:+.2f} behind there, cross {c:.2f}, {g:+.2f} vs the better')
