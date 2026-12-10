#!/usr/bin/env python3
"""Ticks per stretch between the old routes' gates, from academy's 527 at 222 ticks past the door (the start of
every `beam full ... from 222` flight) to the finish: beam libraries' best flights against old whole-course flights,
and the best of each stretch summed. why? a library's best flight says nothing about where it loses; the 527 and
our best flights lose in different stretches (2026-12-10: our best of each stretch over 240 flights summed to
305.8, the best whole flight 310.3, the 527 304.9).

Run from the course directory:

    python3 ../../../tools/beam_stretches.py runs/routes/tight.json [--top K] FILE...

FILE is a beam library (`runs/beam/library/*.json`, its K best flights, 1) or a whole-course `.traj.jsonl`, timed
from where it crosses the plane through the 527's t222 state along its velocity. A gate's window is widened by a
block, since beam flights aren't held to it.
"""
import json
import math
import os
import sys

BASE = "runs/relax/f527_0.3.traj.jsonl"
FROM = 222
DOOR_Z = 205.0
FINISH = {"axis": 2, "sign": 1, "at": -100.0, "lo": [-1e9, -1e9], "hi": [1e9, 1e9]}


def crossing(p, i, g):
    """The first row from `i` past gate `g` in its window, and the fractional tick it crossed at."""
    a, s, at = g["axis"], g["sign"], g["at"]
    f = [m for m in range(3) if m != a]
    for i in range(max(i, 1), len(p)):
        if s * p[i - 1][a] <= at < s * p[i][a] and all(g["lo"][k] - 1 <= p[i][f[k]] <= g["hi"][k] + 1 for k in range(2)):
            u, v = s * p[i - 1][a], s * p[i][a]
            return i, i - 1 + (at - u) / (v - u)
    return None


def stretches(p, gates, start):
    out, i, prev = [], 1, start
    for g in gates + [FINISH]:
        c = crossing(p, i, g)
        if not c:
            return None
        i, t = c
        out.append(t - prev)
        prev, i = t, i + 1
    return out


def positions(path):
    rows = [json.loads(x) for x in open(path).read().splitlines()[3:]]
    return [r["state"]["position"] for r in rows if "state" in r]


def main():
    args = sys.argv[1:]
    top = 1
    if "--top" in args:
        k = args.index("--top")
        top = int(args[k + 1])
        del args[k : k + 2]
    gates_all = json.load(open(args[0]))["gates"]
    ref = positions(BASE)
    door = next(t for t in range(1, len(ref)) if ref[t][2] < DOOR_Z)
    t0 = door + FROM
    gates, i = [], t0 + 1
    for g in gates_all:
        c = crossing(ref, i, g)
        if c:
            gates.append(g)
            i = c[0] + 1
    rows = [("527", stretches(ref[t0:], gates, 0.0))]
    P = ref[t0]
    V = [ref[t0 + 1][k] - ref[t0][k] for k in range(3)]
    n = [v / math.sqrt(sum(w * w for w in V)) for v in V]
    for f in args[1:]:
        name = os.path.basename(f).split(".")[0]
        if f.endswith(".traj.jsonl"):
            p = positions(f)
            for t in range(len(p) - 1):
                a = sum((p[t][k] - P[k]) * n[k] for k in range(3))
                b = sum((p[t + 1][k] - P[k]) * n[k] for k in range(3))
                if a < 0 <= b and math.dist(p[t], P) < 6:
                    rows.append((name, stretches(p[t:], gates, -a / (b - a))))
                    break
        else:
            for q in sorted(json.load(open(f))["flights"], key=lambda q: q["value"])[:top]:
                rows.append((f"{name} {q['value']:.2f}", stretches([x[:3] for x in q["x"]], gates, 0.0)))
    names = [g["name"] for g in gates] + ["finish"]
    print(f"{'stretch ending at':24}" + "".join(f"{x:>8}" for x in names))
    ok = [(n, t) for n, t in rows if t]
    for name, t in sorted(ok, key=lambda r: sum(r[1])):
        print(f"{name[:24]:24}" + "".join(f"{x:8.2f}" for x in t) + f"   sum {sum(t):.2f}")
    others = [t for n, t in ok if n != "527"]
    if others:
        best = [min(t[s] for t in others) for s in range(len(names))]
        print(f"{'best of each (not 527)':24}" + "".join(f"{x:8.2f}" for x in best) + f"   sum {sum(best):.2f}")
    for n, t in rows:
        if not t:
            print(f"{n}: misses a gate")


if __name__ == "__main__":
    main()
