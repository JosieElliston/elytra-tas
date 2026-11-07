"""Every attempt on a course that started the timer, from every replay that saw one.

usage: python3 tools/timer_runs.py OUTDIR --dimension minecraft:ecanyon
                                   --start-box X0 Y0 Z0 X1 Y1 Z1 [--local-only] [REPLAY...]

With no REPLAY, reads every replay in the profile and data/foreign. Writes
OUTDIR/timer_runs.jsonl.gz (one run per line) and prints the census. Logger logs add nothing
here: each session on a course so far also has a replay, with the same local poses.

How a run is known to have started the timer:

    chat      local player, "Timer started!"
    bar       local player with that chat off (Luna): the first action bar of a count
    geometry  remote player, for whom no message comes: a pose outside --start-box

--start-box should be the start area grown a little, so it only says "clearly outside": a
remote pose comes about every 2 ticks, too coarse for the block-changing rule
(docs/emc-course-rules.md). Local attempts that left that box with no timer message are counted
in the census and not written. why? they're walk-offs, which the server kills in the same tick.

A remote flight is dropped if another recording holds the same poses (`same_flight`), noted on
that run's `also_seen`. why not by clock? 1.21.11 replays have none. Remote pieces split by leaving tracking range are joined when the later piece doesn't
begin in the start box. A remote flight seen only in part keeps `head_seen`/`tail_seen` false.

Run: {"id", "source", "player", "local", "evidence", "timer_tick": tick of the message, or null
(its index into "t" is `timer_i`), "outcome": "finish" | "ended" (the server said the attempt
ended) | "cut" (reset or recording end with no such message) | "remote", "time": shown
seconds or null, "end_i": index of the last pose that's part of the attempt, "wall_ms", "head_seen",
"tail_seen", "also_seen", "t", "xyz", "yaw", "pitch", "ground", "glide"}. A local run's
poses start at the reset before it. Its `timer_i` is the message's tick, a few ticks after the
move that fired it.
"""

from __future__ import annotations

import argparse
import bisect
import collections
import gzip
import json
import multiprocessing as mp
import re
import sys
from pathlib import Path

import numpy as np

import extract_run as er
import fit_course
import flashback as fb
import players
import segments

ROOT = Path(__file__).resolve().parents[1]
JOIN_GAP = 1000  # ticks; the most a run's remote pieces can be apart. why? a run is under a minute
SAME_POSE = 0.002  # blocks; a remote sighting of a flight's poses, from the flight's own (1/4096 grid)
TIME_RE = re.compile(r"Your (?:time|attempt lasted): ([\d.]+) seconds")


def inside(p, box) -> bool:
    return all(box[0][k] <= p[k] <= box[1][k] for k in range(3))


def record(source, player, local, ticks, poses, glide):
    return dict(source=source, player=player, local=local, t=ticks,
                xyz=[[round(c, 7) for c in (p.x, p.y, p.z)] for p in poses],
                yaw=[round(p.yaw, 4) for p in poses], pitch=[round(p.pitch, 4) for p in poses],
                ground=[int(p.on_ground) for p in poses], glide=glide, also_seen=[])


def wall(rtc_ticks, rtc, tick):
    i = bisect.bisect_right(rtc_ticks, tick) - 1
    return None if i < 0 else rtc[rtc_ticks[i]] + (tick - rtc_ticks[i]) * 50


def local_runs(r: fb.Replay, name: str, player: str, dim: str, box, census):
    # only changes of dimension. why? each replay chunk's snapshot repeats the login packet, so
    # the same dimension comes up again mid-flight
    dims = []
    for e in r.events:
        if e.kind == "dimension" and (not dims or dims[-1][1] != e.data):
            dims.append((e.tick, e.data))
    spans = [(t, dims[i + 1][0] if i + 1 < len(dims) else r.total_ticks) for i, (t, d) in enumerate(dims) if d == dim]
    rtc_ticks = sorted(r.rtc)
    poses = er.filled_poses(r, 0, r.total_ticks)
    motions = {e.tick for e in r.events if e.kind == "motion"}
    flags = er.flag_timeline(r, r.total_ticks)
    teleports = [t for t in range(1, r.total_ticks - 1) if er.is_teleport(poses, t, motions)]
    out = []
    for lo, hi in spans:
        def Chats(kind):
            return [fit_course.Chat(e.tick, e.tick, e.data) for e in r.events if e.kind == kind and lo <= e.tick < hi]
        events = fit_course.timer_events(Chats("chat"), Chats("actionbar"))
        had_chat = any(e.kind == "chat" and e.data == "Timer started!" and lo <= e.tick < hi for e in r.events)
        timers = [c.tick for c in events if c.text == "Timer started!"]
        # only a teleport back to the start ends an attempt. why? a server correction mid-flight
        # looks the same to is_teleport, and the best run on canyon (16.38 s) has one
        resets = [t for t in teleports if lo < t < hi and inside(xyz3(poses[t]), box)]
        census["teleports mid-flight"] += sum(lo < t < hi for t in teleports) - len(resets)
        cuts = [lo] + resets + [hi]
        # the server's end of an attempt can follow its reset teleport, so ends are searched
        # from the timer to the next timer
        ends = [c for c in events if c.text.startswith(("Course complete!", "Your attempt lasted"))]
        used = set()
        for a, b in zip(cuts, cuts[1:]):
            in_attempt = [t for t in timers if a + 2 <= t < b + 2]
            ticks = [t for t in range(a, b) if t in r.poses]
            if not in_attempt:
                if any(not inside(xyz3(r.poses[t]), box) for t in ticks):
                    census["local left the box, no timer message"] += 1
                continue
            census["extra timer messages in an attempt"] += len(in_attempt) - 1
            T = in_attempt[0]
            used.add(T)
            if len(ticks) < 2:
                census["timer message with no poses after the reset"] += 1
                continue
            limit = min([t for t in timers if t > T] + [hi])
            end = next((c for c in ends if T < c.tick <= limit), None)
            run = record(name, player, True, ticks, [r.poses[t] for t in ticks],
                         [flags.get(t, 0) >> fb.FLAG_GLIDE & 1 for t in ticks])
            finished = end is not None and end.text.startswith("Course complete!")
            m = TIME_RE.search(end.text) if end else None
            last = end.tick if finished else b - 1
            run.update(id=f"{Path(name).stem}:{player}:{T}", evidence="chat" if had_chat else "bar", timer_tick=T,
                       timer_i=bisect.bisect_left(ticks, T), outcome="finish" if finished else "ended" if end else "cut",
                       time=float(m[1]) if m else None, end_i=max(bisect.bisect_right(ticks, last) - 1, 0),
                       wall_ms=wall(rtc_ticks, r.rtc, T), head_seen=True, tail_seen=True)
            out.append(run)
        census["timer messages unplaced"] += len(set(timers) - used)
    return out


def xyz3(p):
    return (p.x, p.y, p.z)


def remote_runs(rec: players.Recording, r: fb.Replay, name: str, dim: str, box, census):
    rtc_ticks = sorted(r.rtc)
    by_player = collections.defaultdict(list)
    for life in rec.lives:
        if life.dimension != dim or life.local:
            continue
        for ticks in segments.cut(life):
            by_player[rec.name_of(life)].append((life, ticks))
    out = []
    for player, pieces in by_player.items():
        pieces.sort(key=lambda x: x[1][0])
        cur = None
        flights = []
        for life, ticks in pieces:
            head = life.poses[ticks[0]]
            if cur is not None and not inside(xyz3(head), box) and ticks[0] - cur[-1][1][-1] <= JOIN_GAP:
                census["remote pieces joined"] += 1
                cur.append((life, ticks))
            else:
                cur = [(life, ticks)]
                flights.append(cur)
        for f in flights:
            ps = [(t, life.poses[t], life) for life, ticks in f for t in ticks]
            if sum(not inside(xyz3(p), box) for _, p, _ in ps) < 2:
                continue
            ticks = [t for t, _, _ in ps]
            glide = [g for life, tk in f for g in segments.glide_at(life, tk)]
            run = record(name, player, False, ticks, [p for _, p, _ in ps], glide)
            i = next(i for i, (_, p, _) in enumerate(ps) if not inside(xyz3(p), box))
            run.update(id=f"{Path(name).stem}:{player}:{ticks[0]}", evidence="geometry", timer_tick=None, timer_i=i,
                       outcome="remote", time=None, end_i=len(ticks) - 1, wall_ms=wall(rtc_ticks, r.rtc, ticks[i]),
                       head_seen=inside(xyz3(ps[0][1]), box), tail_seen=False)
            out.append(run)
    return out


def read_one(args):
    path, dim, box = args
    census = collections.Counter()
    rec = players.load(path)
    if not any(d == dim for _, d in rec.dims):
        return path.name, [], census
    r = fb.Replay.load(path)
    player = rec.names.get(rec.local_uuid, r.metadata.get("name", "?"))
    runs = local_runs(r, path.name, player, dim, box, census) + remote_runs(rec, r, path.name, dim, box, census)
    return path.name, runs, census


def same_flight(a: dict, b: dict) -> bool:
    """Whether a remote flight's poses are poses of b. A remote pose is the 1/4096 grid's copy of
    a move the player sent, so the same flight matches to about that, and no other flight does."""
    pts = np.array(b["xyz"])
    d = [np.min(np.max(np.abs(pts - p), axis=1)) for p in np.array(a["xyz"])[::4]]
    return np.median(d) < SAME_POSE


def dedupe(runs: list[dict], census) -> list[dict]:
    """Drop remote flights that some replay holds locally, then repeats among the remote ones."""
    kept = [x for x in runs if x["local"]]
    by_player = collections.defaultdict(list)
    for x in kept:
        by_player[x["player"]].append(x)
    for x in sorted((y for y in runs if not y["local"]), key=lambda y: -len(y["t"])):
        twin = next((y for y in by_player[x["player"]] if same_flight(x, y)), None)
        if twin:
            twin["also_seen"].append(x["source"])
            census[f"remote sightings dropped, {'local' if twin['local'] else 'remote'} twin"] += 1
        else:
            kept.append(x)
            by_player[x["player"]].append(x)
    return kept


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("outdir", type=Path)
    ap.add_argument("replays", nargs="*", type=Path)
    ap.add_argument("--dimension", required=True)
    ap.add_argument("--start-box", nargs=6, type=float, required=True, metavar="N")
    ap.add_argument("--local-only", action="store_true", help="leave out flights no replay holds locally")
    args = ap.parse_args(argv)
    box = (args.start_box[:3], args.start_box[3:])
    files = args.replays or sorted(fit_course.REPLAYS.glob("*.zip")) + sorted((ROOT / "data/foreign").glob("*/*.zip"))
    with mp.Pool(6) as pool:
        results = pool.map(read_one, [(p, args.dimension, box) for p in files], chunksize=1)
    census = collections.Counter()
    runs = []
    for name, got, c in results:
        census.update(c)
        runs += got
    runs = dedupe(runs, census)
    census["remote flights no replay holds locally"] = sum(not x["local"] for x in runs)
    if args.local_only:
        runs = [x for x in runs if x["local"]]
    # a remote flight seen from the start, kept, still may have been cut by range
    runs.sort(key=lambda x: (x["wall_ms"] or 0))
    args.outdir.mkdir(parents=True, exist_ok=True)
    with gzip.open(args.outdir / "timer_runs.jsonl.gz", "wt") as f:
        for x in runs:
            f.write(json.dumps(x, separators=(",", ":")) + "\n")

    rows = collections.Counter((x["player"], x["source"], x["evidence"], x["outcome"]) for x in runs)
    for k, v in sorted(rows.items()):
        print(f"{v:5d}  {k[0]:<16} {k[2]:<9} {k[3]:<7} {k[1]}")
    print()
    totals = collections.Counter((x["player"], x["outcome"]) for x in runs)
    for k, v in sorted(totals.items()):
        print(f"{v:5d}  {k[0]:<16} {k[1]}")
    print(f"{len(runs):5d}  runs; census: {dict(census)}")
    best = sorted((x for x in runs if x["outcome"] == "finish"), key=lambda x: x["time"])[:5]
    print("fastest:", [(x["time"], x["player"]) for x in best])


if __name__ == "__main__":
    sys.exit(main())
