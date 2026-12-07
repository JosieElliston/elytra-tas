#!/usr/bin/env python3
"""How well simple models predict the `door` bin's values: ticks from a door crossing to a gate's.

Reports how noisy a sample's value is (the spread of its seeds' basins), and a quadratic's held-out
error at several radii around the 527's door state (sample 0), against nearest neighbors. With a
second file (the same states solved to a later gate), how well the shorter horizon ranks them.

usage (from the course directory): python3 door_fit.py runs/door/g1n3.jsonl [runs/door/g2n3.jsonl]
"""
import json
import sys

import numpy as np

LO = np.array([-32.0, 198.0, 1.2, -45.0, -20.0, 0.0])
HI = np.array([-21.0, 210.5, 2.4, 0.0, 15.0, 1.0])
NAMES = ["x", "y", "speed", "climb", "heading", "tau"]


def load(path):
    rows = {}
    for line in open(path):
        r = json.loads(line)
        rows[r["i"]] = r
    return rows


def quad(c):
    n = c.shape[1]
    cols = [np.ones(len(c))] + [c[:, i] for i in range(n)]
    cols += [c[:, i] * c[:, j] for i in range(n) for j in range(i, n)]
    return np.stack(cols, axis=1)


def cv_quad(c, v, folds=5, ridge=1e-6):
    """Held-out residuals of a quadratic, by `folds`-fold cross-validation."""
    idx = np.arange(len(v))
    rng = np.random.default_rng(0)
    rng.shuffle(idx)
    res = np.empty(len(v))
    for f in range(folds):
        test = idx[f::folds]
        train = np.setdiff1d(idx, test)
        a = quad(c[train])
        beta = np.linalg.solve(a.T @ a + ridge * np.eye(a.shape[1]), a.T @ v[train])
        res[test] = v[test] - quad(c[test]) @ beta
    return res


def cv_knn(c, v, k=5):
    d = ((c[:, None, :] - c[None, :, :]) ** 2).sum(-1)
    np.fill_diagonal(d, np.inf)
    nn = np.argsort(d, axis=1)[:, :k]
    w = 1 / np.sqrt(np.take_along_axis(d, nn, 1) + 1e-9)
    return v - (v[nn] * w).sum(1) / w.sum(1)


def main():
    a = load(sys.argv[1])
    ok = {i: r for i, r in a.items() if r["best"] is not None}
    print(f"{sys.argv[1]}: {len(a)} states, {len(ok)} solved")
    ids = sorted(ok)
    c = (np.array([ok[i]["s"] for i in ids]) - LO) / (HI - LO)
    v = np.array([ok[i]["best"] for i in ids])
    ref = ids.index(0) if 0 in ids else None
    if ref is not None:
        print(f"the 527's door state: {np.round(ok[0]['s'], 3)} value {v[ref]:.3f}")

    # noise: how far the second-best basin is, and how often each seed won
    gaps, wins = [], {}
    for i in ids:
        s = sorted(x for x in ok[i]["seeds"] if x is not None)
        distinct = [x for x in s if x > s[0] + 0.05]
        gaps.append(distinct[0] - s[0] if distinct else np.nan)
        k = min(range(len(ok[i]["seeds"])), key=lambda j: ok[i]["seeds"][j] if ok[i]["seeds"][j] is not None else 1e9)
        wins[k] = wins.get(k, 0) + 1
        nseed = sum(x is not None for x in ok[i]["seeds"])
    g = np.array(gaps)
    print(f"value range {v.min():.2f}..{v.max():.2f}, median {np.median(v):.2f}")
    print(f"next basin above the best: median {np.nanmedian(g):.2f}, p10 {np.nanpercentile(g, 10):.2f} ticks; seed that won: {dict(sorted(wins.items()))}")

    print("\nheld-out error (ticks), quadratic vs 5 nearest neighbors, by distance from the 527's state")
    print(" radius  n   quad rms  quad p90   knn rms   value spread")
    if ref is not None:
        dist = np.sqrt(((c - c[ref]) ** 2).sum(1))
        for r in [0.15, 0.2, 0.3, 0.4, 0.6, 10]:
            m = dist <= r
            if m.sum() < 40:
                continue
            rq = cv_quad(c[m], v[m])
            rk = cv_knn(c[m], v[m])
            print(f"  {r:5.2f} {m.sum():4d}  {np.sqrt((rq**2).mean()):8.3f}  {np.percentile(abs(rq), 90):8.3f}  {np.sqrt((rk**2).mean()):8.3f}  {v[m].std():8.3f}")

    if len(sys.argv) > 2:
        b = load(sys.argv[2])
        both = [i for i in ids if b.get(i, {}).get("best") is not None]
        v1 = np.array([ok[i]["best"] for i in both])
        v2 = np.array([b[i]["best"] for i in both])
        d = v2 - v1
        print(f"\n{sys.argv[2]}: {len(both)} solved to both gates")
        rank = lambda x: np.argsort(np.argsort(x))
        print(f"Spearman rank correlation g1 vs g2: {np.corrcoef(rank(v1), rank(v2))[0, 1]:.3f}")
        print(f"g2 - g1: mean {d.mean():.2f}, sd {d.std():.2f}, p10..p90 {np.percentile(d, 10):.2f}..{np.percentile(d, 90):.2f}")
        best1 = v1 <= np.percentile(v1, 20)
        print(f"among g1's best fifth ({best1.sum()}): g2 - g1 sd {d[best1].std():.2f}, rank corr {np.corrcoef(rank(v1[best1]), rank(v2[best1]))[0, 1]:.3f}")
        if 0 in both:
            j = both.index(0)
            print(f"the 527's state: g1 {v1[j]:.2f}, g2 {v2[j]:.2f}; rank by g1 {int(rank(v1)[j])}, by g2 {int(rank(v2)[j])} of {len(both)}")
        cc = (np.array([ok[i]["s"] for i in both]) - LO) / (HI - LO)
        print("what g2 - g1 follows (correlation with each axis):",
              {NAMES[k]: round(float(np.corrcoef(cc[:, k], d)[0, 1]), 2) for k in range(6)})


main()
