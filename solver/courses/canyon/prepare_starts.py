#!/usr/bin/env python3
"""Census of observed Canyon crossings, optionally extracting startup input tapes.

python3 solver/courses/canyon/prepare_starts.py [--extract COUNT] [--id SUBSTRING]
The observed crossing samples require no prefix reconstruction. Extracted startup
tapes are a separate source for rotation-only augmentation with `starts`.
"""

import argparse
import collections
import gzip
import json
from pathlib import Path
import sys

from select_starts import ROOT, candidate

sys.path.insert(0, str(ROOT.parents[2] / "tools"))
import extract_run as er
import flashback as fb


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--extract", type=int, default=0)
    ap.add_argument("--id", default="")
    ap.add_argument("--out", type=Path, default=ROOT / "runs/start-values")
    ap.add_argument("--augment", type=Path, action="append", default=[], help="repair output directory; repeatable")
    args = ap.parse_args()
    args.out.mkdir(parents=True, exist_ok=True)
    bounds = json.loads((ROOT / "course.json").read_text())["regions"]["start_area"]["working"]
    eligible = []
    for kind in ("completed", "incomplete"):
        for line in gzip.open(ROOT / f"runs/partition/{kind}.jsonl.gz", "rt"):
            r = json.loads(line)
            c = candidate(r, bounds)
            if c is not None and args.id in r["id"]:
                eligible.append((r, c))
    rows = [dict({k: c[k] for k in ("id", "player", "kind", "source", "cut_tick", "cut_index", "state", "yaw", "pitch")},
                 timer_offset=r["fire_i"] - c["cut_index"], provenance="observed",
                 check=[dict(position=c["xyz"][i], yaw=c["yaw_path"][i], pitch=c["pitch_path"][i]) for i in (1, 2)]) for r, c in eligible]
    (args.out / "observed.json").write_text(json.dumps(rows, indent=2) + "\n")
    augmented = [row for directory in args.augment for row in json.loads((directory / "augmented.json").read_text())]
    (args.out / "samples.json").write_text(json.dumps(rows + augmented, indent=2) + "\n")
    print(f"{len(rows)} observed crossing samples", flush=True)
    if not args.extract:
        return
    profile = Path.home() / "Library/Application Support/ModrinthApp/profiles/main/flashback/replays"
    paths = {p.name: p for folder in (profile, ROOT.parents[2] / "data/foreign") for p in folder.rglob("*.zip")}
    groups = collections.defaultdict(list)
    # Interleave completed and incomplete runs; extraction never uses finish time.
    kinds = [[pair for pair in eligible if pair[0]["kind"] == kind] for kind in ("completed", "incomplete")]
    ordered = [v[i] for i in range(max(map(len, kinds), default=0)) for v in kinds if i < len(v)]
    for i, (r, c) in enumerate(ordered[:args.extract]):
        groups[r["source"]].append((i, r, c))
    extraction = []
    for source, rs in groups.items():
        path = paths.get(Path(source).name)
        if path is None:
            extraction.extend(dict(id=r["id"], error="source replay missing") for _, r, _ in rs)
            continue
        print(f"reading {path.name}", flush=True)
        replay = fb.Replay.load(path)
        for i, r, c in rs:
            row = dict(id=r["id"], kind=r["kind"], observed_index=next(j for j, v in enumerate(rows) if v["id"] == r["id"]))
            try:
                run = er.Run(r["t"][0], r["timer_tick"], max(c["cut_tick"] + 3, r["timer_tick"] + 2), "startup snapshot", from_last_rest=True)
                header, lines, problems, warnings = er.extract(replay, run, tail=1)
                tape = args.out / f"startup_{i:03}.tas"
                header += [f"reference_id={r['id']}", f"reference_kind={r['kind']}"]
                tape.write_text("\n".join(header + lines) + "\n")
                row.update(tape=str(tape), problems=problems, collision_warnings=len(warnings))
            except (ValueError, KeyError, IndexError, TypeError) as e:
                row["error"] = f"{type(e).__name__}: {e}"
            extraction.append(row)
            (args.out / "extraction.json").write_text(json.dumps(extraction, indent=2) + "\n")
            print(row, flush=True)


if __name__ == "__main__":
    main()
