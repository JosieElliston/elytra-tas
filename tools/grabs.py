"""Find `/etas grab` viewings (and any other `/emcreplay` viewing) in Flashback replays, and check them.

usage: python3 tools/grabs.py [REPLAY.zip ...] [--index INDEX.tsv] [--margin CHUNKS] [--json OUT.jsonl]

With no replays, reads every replay in `<profile>/flashback/replays/` and `data/foreign/*/`.
A viewing is a "Playing replay: ID" chat line; it lasts until the next one or the end of the
dimension visit it moves the viewer into. For each, prints the replay's player's poses (EMC's replay NPC, as
`players.py` reads it), the longest gap between them in ticks, and coverage: the share of those
poses whose chunk column and every column within `--margin` chunks (default 2) the client had
received by the end of the dimension visit. A viewing whose coverage is short of 100% left holes
in the world along the route. Index rows (`<profile>/elytra-tas/grabs/index.tsv`, written by
the mod) with no viewing in the replays read are listed at the end: their Flashback recording is
missing or wasn't read.

`--json` writes one object per viewing: replay, tick, id, player, poses, first_tick, last_tick,
max_gap, coverage, index_outcome.
"""

from __future__ import annotations

import argparse
import csv
import json
import math
import re
from pathlib import Path

import fit_course
import flashback as fb
import players
import world

ROOT = Path(__file__).resolve().parents[1]
INDEX = fit_course.PROFILE / "elytra-tas/grabs/index.tsv"
# e<Course>_<player>_<epoch ms>; ce<Course> for some courses. Player names can hold underscores.
REPLAY_ID = re.compile(r"^c?e[^_]+_(.+)_(\d+)$")


def player_of(replay_id: str) -> str | None:
    m = REPLAY_ID.match(replay_id)
    return m.group(1) if m else None


def read_index(path: Path) -> dict[str, list[dict]]:
    rows: dict[str, list[dict]] = {}
    if not path.is_file():
        return rows
    with path.open(newline="") as f:
        for row in csv.DictReader(f, delimiter="\t"):
            rows.setdefault(row["replay_id"], []).append(row)
    return rows


def visit_end(rec: players.Recording, tick: int) -> int:
    """The last tick of the viewing's dimension visit: EMC moves the viewer to the replay's world
    a tick or so after "Playing replay", so the visit starting within 40 ticks, else the one holding `tick`."""
    starts = [t for t, _ in rec.dims if tick <= t <= tick + 40]
    if starts:
        tick = starts[0]
    for t, _ in rec.dims:
        if t > tick:
            return t - 1
    return rec.total_ticks - 1


def covered(w: world.World, x: float, z: float, margin: int) -> bool:
    cx, cz = math.floor(x) >> 4, math.floor(z) >> 4
    return all((cx + dx, cz + dz) in w.chunks for dx in range(-margin, margin + 1) for dz in range(-margin, margin + 1))


def viewings(path: Path, margin: int, index: dict[str, list[dict]]):
    rec = players.load(path)
    if not rec.replays:
        return []
    replay = None
    worlds: dict[int, world.World] = {}
    out = []
    for k, (t0, rid) in enumerate(rec.replays):
        end = visit_end(rec, t0)
        if k + 1 < len(rec.replays):
            end = min(end, rec.replays[k + 1][0] - 1)
        rows = index.get(rid, [])
        who = rows[-1]["player"] if rows else player_of(rid)
        poses = {}
        for life in rec.lives:
            if life.local or rec.name_of(life) != who:
                continue
            for t, p in life.poses.items():
                if t0 <= t <= end:
                    poses[t] = p
        ticks = sorted(poses)
        row = dict(replay=path.name, tick=t0, id=rid, player=who, poses=len(ticks),
                   first_tick=ticks[0] if ticks else None, last_tick=ticks[-1] if ticks else None,
                   max_gap=max((b - a for a, b in zip(ticks, ticks[1:])), default=None), coverage=None,
                   index_outcome=rows[-1]["outcome"] if rows else None)
        if ticks:
            vend = visit_end(rec, t0)
            if vend not in worlds:
                replay = replay or fb.Replay.load(path)
                worlds[vend] = world.World.from_replay(replay, vend, keep_forgotten=True)
            w = worlds[vend]
            row["coverage"] = sum(covered(w, poses[t].x, poses[t].z, margin) for t in ticks) / len(ticks)
        out.append(row)
    world.scan_replay.cache_clear()
    return out


def main():
    ap = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    ap.add_argument("replays", nargs="*", type=Path)
    ap.add_argument("--index", type=Path, default=INDEX)
    ap.add_argument("--margin", type=int, default=2)
    ap.add_argument("--json", type=Path)
    a = ap.parse_args()
    paths = a.replays or (sorted(fit_course.REPLAYS.glob("*.zip")) + sorted((ROOT / "data/foreign").glob("*/*.zip")))
    index = read_index(a.index)
    seen = set()
    rows = []
    for path in paths:
        for row in viewings(path, a.margin, index):
            rows.append(row)
            seen.add(row["id"])
            cov = "-" if row["coverage"] is None else f"{100 * row['coverage']:.1f}%"
            print(f"{row['replay']}  t{row['tick']:<6} {row['id']:<50} {row['poses']:5d} poses  "
                  f"max gap {row['max_gap'] if row['max_gap'] is not None else '-':>4}  coverage {cov:>6}"
                  f"  index: {row['index_outcome'] or '-'}", flush=True)
    missing = sorted(set(index) - seen)
    if missing:
        print(f"\n{len(missing)} index rows with no viewing in the replays read:")
        for rid in missing:
            r = index[rid][-1]
            print(f"  {rid}  {r['outcome']}  {r['started']}")
    if a.json:
        with a.json.open("w") as f:
            for row in rows:
                f.write(json.dumps(row) + "\n")


if __name__ == "__main__":
    main()
