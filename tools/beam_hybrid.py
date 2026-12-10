#!/usr/bin/env python3
"""A beam library flight as a whole-course hybrid, for `optimize --hybrid` and `route_splice.py`: academy's 527
(`runs/relax/f527_0.3`) up to its state 222 ticks past the door, which is every `beam full ... from 222`
flight's start, then the flight's states and inputs.

Run from the course directory:

    python3 ../../../tools/beam_hybrid.py runs/beam/library/LIB.json runs/hybrid/NAME.traj.jsonl [K]

K picks the library's K-th best flight (0). Row t's input is the one that made row t's state (`state_at(t)` is
row t-1's), so flight control u[i], taken at state x[i], goes on the row holding x[i+1]. why say so? putting it on
x[i]'s row shifts every control a tick, and `optimize` then fails every piece of its first plan (2026-12-10).
"""
import copy
import json
import math
import sys

BASE = "runs/relax/f527_0.3.traj.jsonl"
FROM = 222
DOOR_Z = 205.0


def main():
    lib, out = sys.argv[1], sys.argv[2]
    k = int(sys.argv[3]) if len(sys.argv) > 3 else 0
    lines = open(BASE).read().splitlines()
    head, rows = lines[:3], [json.loads(x) for x in lines[3:]]
    door = next(t for t in range(1, len(rows)) if rows[t]["state"]["position"][2] < DOOR_Z)
    T = door + FROM
    f = sorted(json.load(open(lib))["flights"], key=lambda q: q["value"])[k]
    x0, s = f["x"][0], rows[T]["state"]
    off = max(abs(a - b) for a, b in zip(x0, s["position"] + s["delta_movement"]))
    if off > 1e-5:
        sys.exit(f"the flight starts {off:.2e} off the 527's t{FROM} state")
    out_rows = rows[: T + 1]
    xs, us = f["x"], f["u"]
    last = xs[-1]
    # coast past the finish: `optimize` and `route_splice.py` look for the finish crossing between rows
    xs = xs + [[last[0] + last[3] * j, last[1] + last[4] * j, last[2] + last[5] * j] + last[3:6] for j in range(1, 8)]
    for i in range(1, len(xs)):
        r = copy.deepcopy(rows[min(T + i, len(rows) - 1)])
        r["t"] = rows[T]["t"] + i
        st = r["state"]
        st["position"], st["delta_movement"] = xs[i][:3], xs[i][3:6]
        st.update(on_ground=False, fall_flying=True, pose="fall_flying", main_supporting_block_pos=None)
        for q in ("horizontal_collision", "vertical_collision", "vertical_collision_below", "minor_horizontal_collision"):
            st[q] = False
        if i - 1 < len(us):
            v = xs[i - 1]
            r["input"]["yaw"] = math.degrees(us[i - 1][0] + math.atan2(-v[3], v[5]))
            r["input"]["pitch"] = math.degrees(us[i - 1][1])
        out_rows.append(r)
    h = json.loads(head[0])
    h["source"] = f"beam_hybrid: f527 to t{FROM}, then {lib} #{k} ({f['value']:.2f})"
    head[0] = json.dumps(h)
    open(out, "w").write("\n".join(head + [json.dumps(r) for r in out_rows]) + "\n")


if __name__ == "__main__":
    main()
