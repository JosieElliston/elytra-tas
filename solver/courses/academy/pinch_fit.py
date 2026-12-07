#!/usr/bin/env python3
"""The pinch's value, from the `door` bin's `pinch` samples: ticks from a crossing of `g1` (z 100) to one of
`g2` (the shaft), per opening. Reports a quadratic's held-out error per opening in the gate table's
coordinates (crossing x, y, velocity, tau), and with `--noise FILE` how much 6 times the seeds moved values.
With `--table OUT` it bakes the fits onto `ValueTable` nodes for `door chain`.

usage (from the course directory): python3 pinch_fit.py runs/door/p2.jsonl [--noise runs/door/noise_p2.jsonl] [--table runs/door/pinch_table.json]
"""
import argparse
import json

import numpy as np

OPENINGS = [("A", (-43.5, -42.5), (188.5, 198.0)), ("B", (-38.5, -37.5), (188.5, 198.0)),
            ("door", (-28.75, -24.25), (183.0, 192.5)), ("C", (-16.25, -15.25), (188.5, 198.0)),
            ("D", (-11.25, -10.25), (188.5, 198.0))]
TRIM_SIGMA = 2.5


def table_coords(r):
    """Crossing x, y on the plane z 100, velocity, tau: `Gate::coords`."""
    x = r["x0"]
    tau = r["s"][5]
    return np.array([x[0] - x[3] * tau, x[1] - x[4] * tau, x[3], x[4], x[5], tau])


def quad(c):
    n = c.shape[1]
    cols = [np.ones(len(c))] + [c[:, i] for i in range(n)]
    cols += [c[:, i] * c[:, j] for i in range(n) for j in range(i, n)]
    return np.stack(cols, axis=1)


def fit(c, v, ridge=1e-6):
    a = quad(c)
    return np.linalg.solve(a.T @ a + ridge * np.eye(a.shape[1]), a.T @ v)


def scaled(c, lo, hi):
    return (c - lo) / np.where(hi > lo, hi - lo, 1)


def cv(c, v, folds=5):
    idx = np.random.default_rng(0).permutation(len(v))
    res = np.empty(len(v))
    for f in range(folds):
        test = idx[f::folds]
        train = np.setdiff1d(idx, test)
        res[test] = v[test] - quad(c[test]) @ fit(c[train], v[train])
    return res


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("samples")
    ap.add_argument("--noise")
    ap.add_argument("--table")
    a = ap.parse_args()
    rows = [json.loads(l) for l in open(a.samples)]
    print(f"{a.samples}: {len(rows)} states, {sum(r['best'] is not None for r in rows)} solved")
    ref = next((r for r in rows if r["i"] == 0), None)
    if ref:
        print(f"the 527's pinch crossing: {np.round(table_coords(ref), 3)}, value {ref['best']:.3f}")
    fits = {}
    for o, (name, _, _) in enumerate(OPENINGS):
        rs = [r for r in rows if r.get("opening") == o and r["best"] is not None]
        tried = sum(r.get("opening") == o for r in rows)
        if len(rs) < 30:
            print(f"{name:5s}: {len(rs)} of {tried} solved, too few to fit")
            continue
        c = np.array([table_coords(r) for r in rs])
        v = np.array([r["best"] for r in rs])
        lo, hi = c.min(0), c.max(0)
        cs = scaled(c, lo, hi)
        keep = np.ones(len(v), bool)
        for _ in range(3):
            res = v - quad(cs) @ fit(cs[keep], v[keep])
            keep = res < TRIM_SIGMA * res[keep].std()
        r = cv(cs[keep], v[keep])
        print(f"{name:5s}: {len(rs)} of {tried} solved, {(~keep).sum()} trimmed as poor solves; value {v.min():.1f}..{np.median(v):.1f}..{v.max():.1f}; "
              f"held-out rms {np.sqrt((r**2).mean()):.3f}, p90 {np.percentile(abs(r), 90):.3f}, value sd {v[keep].std():.2f}")
        if np.sqrt((r**2).mean()) < 3.0:  # the doorway and the far slits are too few and 20+ ticks slower
            fits[o] = (fit(cs[keep], v[keep]), lo, hi, v[keep].min(), v[keep].max())
        if ref and o == 0 and o in fits:
            pr = quad(scaled(table_coords(ref)[None], lo, hi)) @ fits[o][0]
            print(f"       the 527's crossing: fit {pr[0]:.3f} against solve {ref['best']:.3f}")
    if a.noise:
        n = [json.loads(l) for l in open(a.noise)]
        d = np.array([(x["old"] - x["new"]) if x["new"] is not None else 0.0 for x in n])
        print(f"\n{a.noise}: {len(n)} states solved again from 6x the seeds")
        print(f"improvement: median {np.median(d):.3f}, mean {d.mean():.3f}, p90 {np.percentile(d, 90):.3f}, max {d.max():.3f}; "
              f"improved by >0.1 on {(d > 0.1).mean():.0%}, by >1 on {(d > 1).mean():.0%}")
    if a.table:
        bake(fits, rows, a.table)


def bake(fits, rows, out):
    """Nodes: each opening's x bounds (the doorway also its middle), y every 1.5, velocity at 4 points, tau 0
    and 1. A node outside every opening, or in one without a fit, reads the worst value plus 5."""
    xs = sorted({x for o, (_, xr, _) in enumerate(OPENINGS) if o in fits for x in (xr[0], xr[1])} | {-26.5})
    ys = list(np.arange(183.0, 198.01, 1.5))
    vel = np.array([table_coords(r)[2:5] for r in rows if r["best"] is not None])
    vnodes = [list(np.linspace(np.percentile(vel[:, k], 2), np.percentile(vel[:, k], 98), 4)) for k in range(3)]
    taus = [0.0, 1.0]
    nodes = [xs, ys, vnodes[0], vnodes[1], vnodes[2], taus]
    worst = max(f[4] for f in fits.values())
    vals = []
    for xi in xs:
        o = next((o for o, (_, xr, yr) in enumerate(OPENINGS) if xr[0] - 1e-9 <= xi <= xr[1] + 1e-9 and o in fits), None)
        for yi in ys:
            for a in vnodes[0]:
                for b in vnodes[1]:
                    for c in vnodes[2]:
                        for t in taus:
                            if o is None:
                                vals.append(worst + 5.0)
                                continue
                            beta, lo, hi, vmin, vmax = fits[o]
                            p = np.array([[xi, yi, a, b, c, t]])
                            v = float((quad(scaled(p, lo, hi)) @ beta)[0])
                            vals.append(float(np.clip(v, vmin - 1.0, worst + 5.0)))
    json.dump({"nodes": nodes, "values": vals}, open(out, "w"))
    print(f"wrote {out}: {len(vals)} values over {[len(n) for n in nodes]} nodes")


main()
