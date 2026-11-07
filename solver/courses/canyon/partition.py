"""Sort canyon's timer_runs.jsonl.gz into what each attempt is good for.

usage: python3 solver/courses/canyon/partition.py    (after tools/timer_runs.py and course.json)

Writes runs/partition/KIND.jsonl.gz, each line a run from timer_runs.py with "kind", "why",
"fire_i" (index of the move that fired the timer), "exit_v", "progress" (route ticks of the course's tape
reached) and "left_line" (the most blocks off that route at x >= 440), and partition.tsv, one row per run.

    completed     finished; seeds for optimizing the whole course
    serious       a real try that didn't finish; prefixes, a library of ebounce routes
    start_probes  flown to find the start faces (STARTS_PROBED below)
    false_starts  the timer started near the start room, with no flight toward the course
    end_probes    flew around near the finish to try its faces, off the line
    partial       a remote flight seen only near its end, no use as a prefix

Leaning toward serious: an attempt is rejected at the start only if it stayed near the room AND left
slowly. The thresholds sit under the slowest clear attempts, and plot_partition renders all rejects.
"""

import gzip
import json
import math
import sys
from collections import Counter, defaultdict
from pathlib import Path

import numpy as np

DIR = Path(__file__).resolve().parent
NEAR_ROOM = 10  # route ticks; reached by anything that really set off
FORWARD_GLIDING = 0.5  # blocks/tick of +x at the exit. why? clear attempts start at 0.6 or more
FORWARD_FALLING = 0.3  # the same, not gliding. why? failed deploys off the ledge carry 0.33-0.57
END_X = 440
LEFT_LINE = 20  # blocks from the tape's route past END_X. why? a slow run that stays on the line reaches 17 and
# enters the finish where clean runs do, while those flying around to try other faces reach 25-75

# (source prefix, first timer tick, last timer tick): sessions of flying out through every face
STARTS_PROBED = [
    ("2026-10-20T00_16_51", 0, 900),
    ("2026-10-20T01_58_12", 0, 2200),
    ("2026-10-20T01_58_12", 4200, 4300),
    ("2026-10-20T01_58_12", 8600, 8950),
    ("2026-10-29T14_11_24", 0, 8959),
    ("2026-11-02T23_50_07", 16000, 19400),
]


def main():
    course = json.loads((DIR / "course.json").read_text())
    start = course["regions"]["start_area"]["working"]
    runs = [json.loads(line) for line in gzip.open(DIR / "runs/timer_runs.jsonl.gz", "rt")]
    ref = next(r for r in runs if r["player"] == "lqmbda" and r["time"] == 16.38)
    route = np.array(ref["xyz"][ref["timer_i"]:ref["end_i"] + 1])

    def in_start(p):
        return all(start["min"][k] <= p[k] < start["max"][k] for k in range(3))

    def fire_i(r):
        x = r["xyz"]
        for i in range(1, len(x)):
            if [math.floor(c) for c in x[i]] != [math.floor(c) for c in x[i - 1]] and not in_start(x[i - 1]):
                return i
        return None

    out = defaultdict(list)
    for r in runs:
        e = r["end_i"]
        fire = (fire_i(r) if r["local"] else r["timer_i"]) or 0
        i = min(fire, e)
        a = np.array(r["xyz"][:e + 1])
        progress = int(np.linalg.norm(a[i:, None] - route[None], axis=2).argmin(1).max())
        j, h = min(i + 2, e), max(i - 1, 0)
        v = (a[j] - a[h]) / max(j - h, 1)
        past = a[a[:, 0] >= END_X]
        left_line = float(np.linalg.norm(past[:, None] - route[None], axis=2).min(1).max()) if len(past) else 0.0
        gliding = r["glide"][i]
        fast = v[0] >= (FORWARD_GLIDING if gliding else FORWARD_FALLING)

        if not r["head_seen"]:
            kind, why = "partial", "remote, seen only from x = %.0f" % r["xyz"][0][0]
        elif left_line >= LEFT_LINE:
            kind, why = "end_probes", f"{left_line:.0f} blocks off the line past x = {END_X}"
        elif r["outcome"] == "finish":
            kind, why = "completed", ""
        elif progress <= NEAR_ROOM and not fast:
            tick = r["timer_tick"]
            probed = any(r["source"].startswith(s) and a0 <= tick <= b0 for s, a0, b0 in STARTS_PROBED)
            kind = "start_probes" if probed else "false_starts"
            why = f"progress {progress}, +x speed {v[0]:.2f}, {'gliding' if gliding else 'not gliding'}"
        else:
            kind, why = "serious", ""
        r.update(kind=kind, why=why, fire_i=fire, exit_v=[round(c, 4) for c in v.tolist()], progress=progress, left_line=round(left_line, 2))
        out[kind].append(r)

    d = DIR / "runs/partition"
    d.mkdir(parents=True, exist_ok=True)
    for f in d.glob("*.jsonl.gz"):
        f.unlink()
    rows = ["kind\tid\tplayer\toutcome\ttime\tprogress\tleft_line\texit_vx\twhy"]
    for kind, of in out.items():
        with gzip.open(d / f"{kind}.jsonl.gz", "wt") as f:
            for r in of:
                f.write(json.dumps(r, separators=(",", ":")) + "\n")
                rows.append("\t".join(str(x) for x in (kind, r["id"], r["player"], r["outcome"], r["time"], r["progress"],
                                                       r["left_line"], r["exit_v"][0], r["why"])))
    (d / "partition.tsv").write_text("\n".join(rows) + "\n")
    print(sum(map(len, out.values())), "runs")
    for kind, of in sorted(out.items()):
        print(f"{len(of):4d} {kind:13s}", dict(Counter(r["player"] for r in of)))


if __name__ == "__main__":
    sys.exit(main())
