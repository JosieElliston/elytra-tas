"""Fit a course file (EMC's rules for one map) from Flashback replays and logger logs.

usage: python3 tools/fit_course.py COURSE -o OUT.json [--world WORLD.gz] [--tape TAPE.tas]
       python3 tools/fit_course.py COURSE --boosters-into COURSE.json

COURSE names an entry of COURSES below (its sources: replays, logs, tape, world). The
fit's evidence and brackets go to stdout. `solver/crates/etas` reads the file.
`--boosters-into` fits only the boosters (from the entry's `boosters`, `booster_logs`
and `booster_replays`) and writes them into an existing course file; for courses fitted
by other means (the hand-written alpine test course).

Course file format, version 4. This docstring is the spec; `etas::course` reads it and
rejects older versions, whose regions assume the first pose over a face fires.
One JSON object:

    format          "etas-course"
    version         4; a reader rejects versions it doesn't know
    name            course name
    dimension       dimension key the sources were matched on
    world           {"path": world file, relative to the course file,
                     "content_sha256": the world header's content_sha256,
                     "extract": the extract_world.py command that wrote it}
                    A reader rejects a world whose hash differs.
    fitted_from     {"replays": [{"name", "sha256"}], "logs": [{"name", "sha256"}],
                     "excluded": [{"name", "why"}], "tool": "fit_course.py",
                     "commit", "dirty", "fitted_at"}
    observation     how a client tick's pose becomes server-observed state (below)
    start           the recorded prefix the solver starts from (below)
    regions         {name: region}; rules refer to them by name (below)
    rules           {"timer_start": rule, "finish": rule, "kill": [rule, ...]}
    ground_allowed  [region names]: where the ground may be touched while the timer
                    runs. Separate from the timer-start region. why? secrets you can
                    stand on and odd start areas exist on other maps.
    boosters        [booster, ...] (below)

Observed state. The server judges the position, onGround and glide flag of a client's
move packets, so a rule is a predicate over (x, y, z, on_ground, fall_flying) of a
tick's end pose, which is what that tick's move packet carries. `observation` records:
    tick_chat_lag   [lo, hi]: a timer or finish message reaches the client this many ticks
                    after the end of the tick whose move fired it, in the .tas tape's tick
                    numbering (a chat on tape tick C answers the move of tick C - L). From
                    logger round trips; see `lag` in the fit output for the per-session
                    numbers.
    note            free text

Start:
    source          the tape (path relative to the repo root) and its sha256
    pose            [x, y, z, yaw, pitch] as hex float bits (doubles, then floats), the
                    pose after the reset teleport, at rest
    inputs          [[yaw_bits, pitch_bits, keys], ...] for tape ticks 1..glide_tick,
                    keys as in .tas; the deploy is the last one
    glide_tick, timer_tick, finish_tick, finish_text: the tape's header values

Region: an axis-aligned box over the observed position (feet), min <= p <= max on each
axis (a reader takes a null bound as unbounded; the fit writes none), or a union of them.
    working         {"min": [x, y, z], "max": [x, y, z]}: the box rules use
    also            [box, ...], optional: more boxes; the region is their union with
                    `working`. Set by hand from the course's `region_also` entry (copies of
                    `working` with some faces replaced), with why in `note`. why by hand? the
                    fit finds one box's faces, and a staircase like canyon's finish needs
                    flights aimed at each row (courses/canyon/src/bin/finish_map.rs).
    faces           {"x_min": "fitted" | "assumed" | "override", ...}: override is set by the
                    course's `face_overrides` entry, with why in `note`; fitted is the whole number
                    between the points the data puts inside and outside if there is just one,
                    else their midpoint; assumed is the inside points' hull moved 1 block out,
                    where no outside point stops it within 64 blocks (the data says nothing
                    about that face). why whole? most faces are
                    whole numbers of the feet position (docs/emc-course-rules.md).
    status          "fitted" if every face is, else "provisional"
    evidence        counts and source points

Rule:
    event           "moved" (the timer start and the finish): under EMC's current rules, on
                    the first move where `when` holds; under the old ones (runs before the
                    2026-11/12 fixes, `etas --old-rules`), on the first move that changes the
                    block (floor of the position, any axis) while `when` holds at the pose
                    before the move. "any": on every observed state where `when` holds
    when            predicate: {"in": region} | {"not": p} | {"and": [p...]} |
                    {"or": [p...]} | {"field": "on_ground" | "fall_flying"}
    after, until    rule names bounding the ticks it is checked on ("start" is tick 1)
    status          "fitted" | "provisional", and why in `note`
    evidence        what the fit saw

Booster: a volume that sets your velocity (boosters.py's docstring has the
measurements; docs/emc-course-rules.md, the summary).
    name            course-local name
    speed           blocks per tick. The velocity the client receives for a move with
                    float rotation (yaw, pitch) is, in doubles: yaw' = Mth.wrapDegrees(yaw)
                    (the server's copy); d = (-cos p sin y, -sin p, cos p cos y) with
                    p = toRadians(pitch), y = toRadians(yaw') (Bukkit's
                    Location.getDirection); per axis c = (int)(clamp(speed d, -3.9, 3.9)
                    * 8000) / 8000.0 (the pre-1.21.9 velocity packet); then LpVec3 write
                    and read (26.2's packet, re-encoded for the client).
                    `etas::booster::payload` is the reference.
    region          a region (as above) over the position of the move whose rotation
                    the boost carries
    inner           {"min", "max"}: the hull of the moves a boost carried; `entry` and
                    `settle` count from and within it
    delays          [d, ...]: the velocity acts on the physics of tick n + d, n the tick
                    of that move (tape numbering). One case per delay: the server's tick
                    phase against the client's picks one, and it holds within a visit
    entry           a visit is a run of consecutive ticks whose moves are inside the
                    region; its first boost comes on one of its first entry + 1 ticks
    settle          the settle - 1 inside ticks after the first boost may or may not
                    boost; every inside tick after those does, and none outside
    status          "provisional": the trigger isn't a function of the observed
                    state (which of the maybe ticks boost is not predictable from the
                    data), and visits with a move on the ground don't follow the rules
    note, evidence  what the fit saw: inside and outside points, delays, the first-boost
                    index per visit, sure misses, grounded visits

Killing blocks are the world's (`world::Effect::Climbable` ends the glide, so it kills
here, as unknown space does); kill rules here are the course's own.

This fit assumes the old rules throughout (block-changing moves, the 5-tick ground check):
every log and replay it reads was flown before EMC's fixes. A session flown since 2026-12-01
would need the current rules here, which this doesn't model yet. The faces it fits are geometry
and hold under both (academy's y 199 and z -100 matched the current rules on 2026-12-01).

How events become evidence: a finish's event is not its chat but the action bar's `Time:`
line going blank, in the tick the timer stopped. why? on most accounts EMC sends "Course
complete!" 3-5 ticks later (`timer_events`). A timer or finish event at tape tick C was fired
by the move of C - L for some L in the lag band. Only a move that changes the block says
anything, and what it says is about the pose before it (`moved`): block-changing moves before
the band didn't fire, so their previous poses are on the near side of the rule, and the
band's latest block-changing move is taken to be the one that fired, so its previous pose is on
the far side. The move just before the band is left out, since its chat could still be
late. With a logger log, the band is the moves sent
D_lo..D_hi before the chat was decoded (D_lo: the fastest tick-end reply, less 10 ms;
D_hi: the slowest tick-end reply plus a tick, both from `use_item`; the tick covers server
lag, which delays tick-end replies), plus one move newer, as a chat can beat those replies.
A longer lag spike pushes a chat past its band, and the moves just before the band then
sit on the wrong side; where that puts an outside point inside the hull of the inside
points, the fit drops those pre-band points (`drop_contradicted`) and lists them in the
region's `evidence.dropped`.
"""

from __future__ import annotations

import argparse
import bisect
import datetime
import gzip
import hashlib
import json
import math
import struct
import subprocess
import sys
from collections import Counter
from dataclasses import dataclass, field
from pathlib import Path

import boosters
import flashback as fb
import netlog
import world

ROOT = Path(__file__).resolve().parents[1]
PROFILE = Path.home() / "Library/Application Support/ModrinthApp/profiles/main"
REPLAYS = PROFILE / "flashback/replays"
LOGS = PROFILE / "elytra-tas/logs"

COURSES = {
    "burrowed_grove": dict(
        dimension="minecraft:eburrowedgrove",
        tape="tas/burrowed_grove.tas",
        world="solver/courses/burrowed_grove/burrowed_grove.world.gz",
        world_extract=("python3 tools/extract_world.py <replays>/2026-10-19T23_03_50.zip --tick 24788 "
                       "--bounds -90 -64 -66 45 190 100 -o solver/courses/burrowed_grove/burrowed_grove.world.gz"),
        # replays without a log of the same session
        replays=["2026-10-19T23_03_50.zip", "2026-10-19T23_25_42_ebounce.zip",
                 "2026-10-20T00_00_14_burrowed_grove_three.zip", "2026-10-20T00_18_41.zip",
                 "2026-10-20T00_21_02.zip"],
        # logs; each replaces the replay of the same session (named for provenance)
        logs={"2026-10-20_01-24-23.tsv.gz": "2026-10-20T01_25_47.zip",
              "2026-10-20_01-41-33.tsv.gz": "2026-10-20T01_44_58_burrowed_grove.zip",
              "2026-10-20_18-05-35.tsv.gz": "2026-10-20T18_24_43.zip",
              "2026-10-20_18-26-16.tsv.gz": "2026-10-20T19_14_21.zip"},
        excluded={"2026-10-20_02-50-17.tsv.gz / 2026-10-20T08_50_11_overnight.zip":
                  "unfocused client: ticks and moves go out in pairs, so the one-pose-per-"
                  "server-tick model doesn't hold (README, EMC course rules); its ~600 runs "
                  "replay the tape, so their poses add nothing to the geometry"},
        # both -35 and -34 are in the bracket
        face_overrides={"finish": {"x_max": (
            -35.0, "Of the whole numbers in the bracket, the one that gives the course tape's shown time.")}},
    ),
    "super_classic_downtown": dict(
        dimension="minecraft:cesuperclassicdowntown",
        tape="solver/courses/super_classic_downtown/ebounce_run4.tas",
        world="solver/courses/super_classic_downtown/super_classic_downtown.world.gz",
        world_extract=("python3 tools/extract_world.py <replays>/2026-10-19T23_25_42_ebounce.zip --tick 10900 "
                       "--bounds -96 0 -128 47 143 -17 -o "
                       "solver/courses/super_classic_downtown/super_classic_downtown.world.gz"),
        replays=["2026-10-19T23_25_42_ebounce.zip"],
        logs={"2026-10-20_01-45-07.tsv.gz": "2026-10-20T01_49_25_super_classic_downtown.zip",
              "2026-10-20_01-50-02.tsv.gz": None,
              "2026-10-30_01-58-29.tsv.gz": "2026-10-30T02_08_05.zip",
              "2026-10-31_18-52-03.tsv.gz": None,
              "2026-10-31_20-06-39.tsv.gz": "2026-10-31T20_34_14.zip"},
        excluded={},
        # both -65 and -64 are in the bracket
        face_overrides={"start_area": {"z_max": (
            -64.0, "Of the whole numbers in the bracket, the one that gives the course tape's shown time.")}},
    ),
    "academy": dict(
        dimension="minecraft:eacademy",
        tape="solver/courses/academy/lqmbda_34.02.tas",
        world="solver/courses/academy/academy.world.gz",
        world_extract=("python3 tools/extract_world.py <replays>/2026-11-03T22_40_44_academy.zip --bounds -112 -64 -224 "
                       "127 319 287 -o solver/courses/academy/academy.world.gz"),
        # 1.21.11, no log, no timer chat (its timer starts come from the action bar). Its
        # timer lags 4-5 ticks against the logged sessions' start box, in REPLAY_LAG.
        replays=["data/foreign/luna/2026-11-04_academy.zip"],
        logs={"2026-11-03_20-52-45.tsv.gz": "2026-11-03T22_40_44_academy.zip",
              "2026-11-03_22-57-29.tsv.gz": "2026-11-03T23_42_06_academy.zip",
              "2026-10-20_18-05-35.tsv.gz": "2026-10-20T18_24_43.zip",
              # the `/etas queue` probes of the start and finish faces
              "2026-11-05_22-49-18.tsv.gz": None},
        excluded={},
        # fast exits leave both 205 and 206 in the bracket
        face_overrides={"start_area": {"z_min": (
            205.0, "Probes flown 2026-11-05 22:49-23:30 EST: every timer start fired on the move the rule "
                   "picks with this face (docs/emc-course-rules.md).")}},
    ),
    "canyon": dict(
        dimension="minecraft:ecanyon",
        tape="solver/courses/canyon/lqmbda_16.38.tas",
        world="solver/courses/canyon/canyon.world.gz",
        world_extract=("python3 tools/extract_world.py <replays>/2026-11-02T23_50_07_canyon.zip --bounds -336 -64 -32 "
                       "559 255 255 -o solver/courses/canyon/canyon.world.gz"),
        # replays without a log of the same session. Luna's is 1.21.11 with the timer chat off,
        # as on academy.
        replays=["2026-10-20T00_16_51_canyon.zip", "data/foreign/luna/2026-11-04_canyon.zip"],
        logs={"2026-10-20_01-24-23.tsv.gz": "2026-10-20T01_25_47.zip",
              "2026-10-20_01-32-20.tsv.gz": "2026-10-20T01_32_50.zip",
              "2026-10-20_01-50-02.tsv.gz": "2026-10-20T01_58_12_canyon.zip",
              "2026-10-20_18-05-35.tsv.gz": "2026-10-20T18_24_43.zip",
              "2026-10-29_14-03-53.tsv.gz": "2026-10-29T14_11_24.zip",
              "2026-10-31_22-26-51.tsv.gz": "2026-11-01T00_11_20.zip",
              "2026-11-02_22-51-58.tsv.gz": "2026-11-02T23_50_07_canyon.zip",
              "2026-11-03_23-42-16.tsv.gz": "2026-11-04T00_15_32_canyon.zip"},
        excluded={"2026-11-04_00-16-37.tsv.gz / 2026-11-04T00_31_18_canyon_pingspoof.zip":
                  "ping spoofed, messages 8-10 ticks after their move: its log has no tick-end replies to set a "
                  "lag band from, so the default band puts poses past the faces inside the start area"},
        face_overrides={
            "start_area": {"y_max": (
                178.0, "A late chat leaves a pose at 177.999 in the band. At each session's usual lag, moves from "
                       "y 177.993 don't fire and from 178.006 do (docs/emc-course-rules.md).")},
            "finish": {"x_min": (
                495.0, "the finish is a staircase of block columns, symmetric about z 44: x >= 495 at z 34-54, "
                       "and the boxes in region_also nearer z 44 (docs/emc-course-rules.md). Measured 2026-11-07 "
                       "by deftenvy flights along each z row (finish_map.rs) and logged finishes: at z 43-46 moves "
                       "from x 491.996 don't fire and from 492.004 do."),
                       "x_max": (501.6, "not reached: the farthest pose seen to fire is x 500.58 (z 54.99, "
                                 "flight m55 of 2026-11-07), plus a block, as for an assumed face.")}},
        region_also={"finish": [
            ({"x_min": 494.0, "z_min": 36.0, "z_max": 53.0}, "x >= 494 at z 36-52"),
            ({"x_min": 493.0, "z_min": 38.0, "z_max": 51.0}, "x >= 493 at z 38-50"),
            ({"x_min": 492.0, "z_min": 41.0, "z_max": 48.0}, "x >= 492 at z 41-47")]},
    ),
    # also `--boosters-into` the hand-written test course (crates/etas/tests/data/alpine)
    "alpine": dict(
        dimension="minecraft:ealpine",
        # run 2 of the 00:09 replay (15.46 s): run 3 (14.80 s) starts mid-glide off the
        # reset pose, which playback can't reproduce
        tape="solver/courses/alpine/recorded.tas",
        world="solver/courses/alpine/alpine.world.gz",
        world_extract=("python3 tools/extract_world.py <replays>/2026-10-20T00_09_57_alpine.zip --tick 2961 "
                       "--bounds -96 150 -150 16 256 240 -o solver/courses/alpine/alpine.world.gz"),
        replays=["2026-10-20T00_09_57_alpine.zip"],
        # the log's session saved the replay named (by end times; 01_27_31 has no completed run)
        logs={"2026-10-20_01-26-31.tsv.gz": "2026-10-20T01_27_31.zip",
              "2026-10-20_01-32-58.tsv.gz": "2026-10-20T01_33_24.zip",
              "2026-10-20_01-58-55.tsv.gz": "2026-10-20T02_06_28_alpine.zip"},
        excluded={},
        # search: a box around the booster that holds every boost of its speed there
        boosters=[dict(name="ring_1", speed=1.4, search=[[-40, 164, -114], [-24, 180, -104]],
                       note="the ring of green blocks at z = -112, flown through toward +z"),
                  dict(name="gold_ring", speed=2.5, search=[[-5, 158, -75], [4, 172, -60]],
                       note="the gold-block ring at x = -2, flown through toward +x"),
                  dict(name="ring_3", speed=2.5, search=[[-73, 164, 38], [-62, 176, 50]])],
        booster_logs=["2026-10-20_01-26-31.tsv.gz", "2026-10-20_01-32-58.tsv.gz", "2026-10-20_01-58-55.tsv.gz"],
        # replays without a log of the same session
        booster_replays=["2026-10-20T00_09_57_alpine.zip"],
    ),
}

START_RADIUS = 2.0  # a pose within this of the start pose, after a jump, is a reset
REPLAY_LAG = (2, 5)  # ticks; for replays without a log (logged sessions, one tick wider)
# The ground kill isn't sent at the touch: a server task every 5 ticks kills a player who isn't gliding
# then and isn't in the finish (docs/emc-course-rules.md). A check on the touch's own tick spares (the
# glide ends later in that tick), and so does one on the tick that handles the first move inside. So
# a run is spared if the server handles that move before the next check after the touch's tick: always
# at 1 server tick from the touch to that move, 4 in 5 at 2, ..., 1 in 5 at 5, never at 6 (100 of 104
# probes, canyon 2026-11-07). Counted here in client ticks, which can differ from server ticks by one;
# by touch to the first pose inside, 1 survived 29 of 29 in the replays. Redeploying spares a touch
# the same way, which this rule doesn't model.
# why `plans: always`? the 5-tick check is gone (EMC fixed it; rerun 2026-12-01 18:07 EST): it runs
# every tick, so a slide of 1 server tick into the finish survives and 2-6 never do. `max: 5` stays
# for judging records flown before the fix. Until then plans had `max`, sliding up to 5 ticks at a
# chosen phase of the check (josie, 2026-11-07 15:30 EST); `always` too (josie, 2026-12-01).
GRACE = {"region": "finish", "always": 1, "max": 5, "plans": "always"}
DEFAULT_D = (66e6, 160e6)  # ns, when a log has no use_item round trips
GROW_STEP = 0.01  # blocks
GROW_MAX = 64.0  # blocks; a face that grows this far stops there, marked "limit"
FINISH_CHAT_DELAY = 10  # ticks; the most a "Course complete!" follows the timer's stop


def sha256_file(p: Path) -> str:
    h = hashlib.sha256()
    with open(p, "rb") as f:
        for b in iter(lambda: f.read(1 << 20), b""):
            h.update(b)
    return h.hexdigest()


def fbits(v: float) -> str:
    return struct.pack(">f", v).hex()


def dbits(v: float) -> str:
    return struct.pack(">d", v).hex()


# --- observations ------------------------------------------------------------------


@dataclass
class Obs:
    """A pose the server may have judged: a move packet, or a replay's tick-end pose."""
    key: float  # time order: ns for logs, tick for replays
    tick: int
    pos: tuple[float, float, float]
    on_ground: bool


@dataclass
class Chat:
    key: float  # decode time (logs) or tick (replays)
    tick: int
    text: str
    used_item: bool | None = None  # a use_item went out shortly before (logs only)


def moved(obs: list[Obs], i: int) -> bool:
    """Whether move `i` changes the block, the only moves the timer looks at."""
    return i > 0 and any(math.floor(a) != math.floor(b) for a, b in zip(obs[i - 1].pos, obs[i].pos))


def prior(obs: list[Obs], src: str, i0: int, i1: int) -> list:
    """The poses before the block-changing moves in obs[i0:i1], as evidence points."""
    return [(obs[i - 1].pos, f"{src}@{obs[i - 1].tick}") for i in range(i0, i1) if moved(obs, i)]


@dataclass
class Session:
    name: str
    kind: str  # "log" or "replay"
    obs: list[Obs]
    chats: list[Chat]
    resets: list[float]  # keys of reset teleports
    d_lo: float = 0.0
    d_hi: float = 0.0
    lag_note: str = ""

    def lag_hi(self) -> float:
        """The longest a timer or finish event follows the pose it judged, in `key` units."""
        return self.d_hi if self.kind == "log" else REPLAY_LAG[1]

    def band(self, chat: Chat) -> tuple[list[int], int | None]:
        """Indices into obs of the lag band for `chat` (oldest first), and the index just
        before the band (left out)."""
        keys = [o.key for o in self.obs]
        if self.kind == "log":
            lo = bisect.bisect_left(keys, chat.key - self.d_hi)
            hi = bisect.bisect_right(keys, chat.key - self.d_lo)
            # the latest move older than d_hi fired it if nothing in the band did, and so can
            # the first one newer than d_lo: d_lo is a main-thread reply's, and these chats
            # come from the move handler, about one ping after the move
            idx = list(range(max(lo - 1, 0), min(hi + 1, len(keys))))
        else:
            idx = [i for i, o in enumerate(self.obs)
                   if chat.tick - REPLAY_LAG[1] <= o.tick <= chat.tick - REPLAY_LAG[0]]
        before = idx[0] - 1 if idx and idx[0] > 0 else None
        return idx, before


def timer_events(chats: list[Chat], bars: list[Chat]) -> list[Chat]:
    """`chats` with the action bar's account of the timer folded in. `bars` is every
    action bar line in order: `Time: X   Best Time: Y` each tick while the timer runs,
    then a blank line in the tick it stops.
    - A finish moves to the bar's stop before it. why? `lqmbda`'s finishes come 3-5 ticks
      after the stop, and the stop agrees with the shown time (34.02 s: 680 ticks after
      the timer chat, the chat 683); `deftenvy`'s share its tick (docs/emc-course-rules.md).
    - A session with no "Timer started!" (a client with that chat off) gets one at each
      first bar of a count. why first? the count restarts near 0 then."""
    stops, starts, prev = [], [], None
    for b in bars:
        running = b.text.startswith("Time:")
        if running and prev is None:
            starts.append(Chat(b.key, b.tick, "Timer started!"))
        if not running and prev is not None:
            stops.append(b)
        prev = b if running else None
    out = []
    for c in chats:
        if c.text.startswith("Course complete!"):
            i = bisect.bisect_right([x.key for x in stops], c.key) - 1
            if i >= 0 and c.tick - stops[i].tick <= FINISH_CHAT_DELAY:
                c = Chat(stops[i].key, stops[i].tick, c.text, c.used_item)
        out.append(c)
    if not any(c.text == "Timer started!" for c in out):
        out = sorted(out + starts, key=lambda c: c.key)
    return out


def replay_path(name: str) -> Path:
    """A replay in the profile's folder, or a path from the repo root (someone else's)."""
    return ROOT / name if "/" in name else REPLAYS / name


def replay_session(name: str, dim: str) -> Session:
    path = replay_path(name)
    r = fb.Replay.load(path)
    dims = [(e.tick, e.data) for e in r.events if e.kind == "dimension"]

    def in_dim(t):
        cur = None
        for tt, d in dims:
            if tt <= t:
                cur = d
        return cur == dim

    obs, cur = [], None
    for t in range(r.total_ticks):
        cur = r.poses.get(t, cur)
        if cur is not None and in_dim(t):
            obs.append(Obs(t, t, (cur.x, cur.y, cur.z), cur.on_ground))
    chats = [Chat(e.tick, e.tick, e.data) for e in r.events if e.kind == "chat" and in_dim(e.tick)]
    bars = [Chat(e.tick, e.tick, e.data) for e in r.events if e.kind == "actionbar" and in_dim(e.tick)]
    chats = timer_events(chats, bars)
    return Session(name, "replay", obs, chats, resets_of(obs), lag_note=f"replay band {REPLAY_LAG}")


def resets_of(obs: list[Obs]) -> list[float]:
    """Keys where the pose jumps onto the start (the reset teleport)."""
    if not obs:
        return []
    out = []
    for a, b in zip(obs, obs[1:]):
        if math.dist(a.pos, b.pos) > 2.0 and math.dist(b.pos, START) < START_RADIUS:
            out.append(b.key)
    return out


def log_session(name: str, dim: str) -> Session:
    log = netlog.load(LOGS / name)
    # the dimension timeline, from login/respawn handled packets
    dims = []
    for i in log.inbound:
        if i.name in ("login", "respawn") and i.t_handle and i.details:
            dims.append((i.t_handle, i.details[0]))
    dims.sort()

    def in_dim(t):
        cur = None
        for tt, d in dims:
            if tt <= t:
                cur = d
        return cur == dim

    obs, last = [], None
    for o in log.outbound:
        m = o.move()
        if m is None:
            continue
        if m["x"] is not None:
            last = (m["x"], m["y"], m["z"])
        if last is not None and in_dim(o.t_send):
            obs.append(Obs(o.t_send, o.tick, last, m["on_ground"]))
    uses = sorted(o.t_send for o in log.outbound if o.name == "use_item")
    chats = []
    for i in log.inbound:
        if i.name == "system_chat" and i.details and i.t_handle and in_dim(i.t_decode):
            k = bisect.bisect_left(uses, i.t_decode)
            used = k > 0 and i.t_decode - uses[k - 1] < 1000e6
            chats.append(Chat(i.t_decode, i.handle_tick, i.details[-1], used))
    bars = [Chat(i.t_decode, i.handle_tick, i.details[-1]) for i in log.inbound
            if i.name == "set_action_bar_text" and i.details and i.t_handle and in_dim(i.t_decode)]
    chats = timer_events(chats, sorted(bars, key=lambda c: c.key))
    # round trips of use_item: the plugin's packet-handler reply (player_position) and
    # the vanilla tick-end reply (block_changed_ack)
    fast, slow = [], []
    for u in uses:
        if not in_dim(u):
            continue
        for kind, acc in (("player_position", fast), ("block_changed_ack", slow)):
            j = next((i for i in log.inbound if i.name == kind and i.t_decode > u), None)
            # under 40 ms is a teleport the server sent anyway, not a reply
            if j is not None and 40e6 < j.t_decode - u < 250e6:
                acc.append(j.t_decode - u)
    # timer and finish events go out at a server tick end, so a handler reply's round trip
    # is too short for them: it let the band reach a move one tick too late, which moved
    # every fitted face one tick of travel out (academy's z_min: 203.7 for 205)
    d_lo = min(slow, default=DEFAULT_D[0]) - 10e6
    d_hi = max(slow) + 60e6 if slow else DEFAULT_D[1]
    note = (f"use_item replies: handler {len(fast)} (min {d_lo / 1e6:.0f} ms), tick end {len(slow)} "
            f"(max {max(slow) / 1e6 if slow else float('nan'):.0f} ms); band {d_lo / 1e6:.0f}..{d_hi / 1e6:.0f} ms")
    resets = [i.t_handle for i in log.inbound if i.name == "player_position" and i.details and in_dim(i.t_handle)
              and math.dist(tuple(float(v) for v in i.details[1:4]), START) < START_RADIUS]
    return Session(name, "log", obs, chats, sorted(resets), d_lo, d_hi, note)


# --- evidence ----------------------------------------------------------------------


@dataclass
class Evidence:
    start_in: list = field(default_factory=list)  # (pos, source)
    start_out: list = field(default_factory=list)
    finish_in: list = field(default_factory=list)
    finish_out: list = field(default_factory=list)
    touches: list = field(default_factory=list)  # dicts
    events: dict = field(default_factory=lambda: {"timer": 0, "finish": 0, "attempts": 0})
    lag: list = field(default_factory=list)
    runs: list = field(default_factory=list)  # completed runs: (session, attempt start index, timer chat, finish chat)


def is_end(text: str) -> bool:
    return text.startswith("Your attempt lasted") or text.startswith("Course complete!")


def collect(s: Session, ev: Evidence):
    ev.lag.append({"session": s.name, "kind": s.kind, "note": s.lag_note})
    obs = s.obs
    keys = [o.key for o in obs]
    chats = [c for c in s.chats if c.text == "Timer started!" or is_end(c.text)]
    bounds = sorted(s.resets) + [math.inf]
    src = s.name
    # attempts: from each reset to the next
    for a, b in zip([-math.inf] + bounds[:-1], bounds):
        if a == -math.inf:
            continue
        ia, ib = bisect.bisect_left(keys, a), bisect.bisect_left(keys, b)
        cs = [c for c in chats if a <= c.key < b]
        timer = next((c for c in cs if c.text == "Timer started!"), None)
        end = next((c for c in cs if is_end(c.text) and (timer is None or c.key > timer.key)), None)
        ev.events["attempts"] += 1
        if timer is None:
            # never left the start area (by the rule), up to the next reset or attempt end
            # less the attempt's last poses: their timer chat may have come after the reset
            stop = bisect.bisect_left(keys, keys[ib - 1] - s.lag_hi()) if ib > ia else ib
            for c in cs:
                if is_end(c.text):
                    # leaving without gliding starts the timer and kills, with no timer
                    # chat, so such an attempt doesn't say where the start area ends
                    stop = ia
            ev.start_in += prior(obs, src, ia + 1, stop)
            touches(s, ia, stop, None, None, ev, timer_running=False)
            continue
        ev.events["timer"] += 1
        band, before = s.band(timer)
        band = [i for i in band if i > ia]
        fired = [i for i in band if moved(obs, i)]
        if not fired:
            continue
        ev.start_in += prior(obs, src, ia + 1, before or ia)
        p = obs[fired[-1] - 1]
        ev.start_out.append((p.pos, f"{src}@{p.tick} (timer chat @{timer.tick})"))
        touches(s, ia, band[0], None, None, ev, timer_running=False)
        t0 = band[-1]
        if end is None:
            continue
        eband, ebefore = s.band(end)
        if end.text.startswith("Course complete!"):
            ev.events["finish"] += 1
            ev.runs.append((s, ia, timer, end, eband))
            ev.finish_out += prior(obs, src, t0 + 1, ebefore or t0)
            touches(s, t0, eband[0], end, None, ev, timer_running=True)
        else:
            ev.finish_out += prior(obs, src, t0 + 1, ebefore or t0)
            touches(s, t0, ib, end, end, ev, timer_running=True)


def timed(text: str) -> list[int]:
    """Server ticks a 'Your time: X seconds' can stand for: EMC's timer is wall-clock
    time between two server ticks, so its digits below a tick are noise. Observed up to
    0.03 s off a whole number of ticks (academy, 31.22 s for 625), hence the window."""
    x = float(text.split("Your time:")[1].split()[0])
    return [n for n in range(round(x / 0.05) - 1, round(x / 0.05) + 2) if abs(n * 0.05 - x) <= 0.035]


def in_box(p, box) -> bool:
    lo, hi = box["min"], box["max"]
    return all((lo[k] is None or lo[k] <= p[k]) and (hi[k] is None or p[k] <= hi[k]) for k in range(3))


def timed_finishes(ev: Evidence, start_area: dict):
    """Finish evidence from completed runs, anchored on the timer: the rule picks the move
    that started it, and the finish fired that many ticks (`timed`) later, one move per tick
    in a steady session. Runs where the start evidence leaves that move open (the inside points' hull
    and the box grown from it disagree), or the anchored move falls outside the finish chat's lag band or doesn't change the
    block, fall back to the band (the pose before its latest block-changing move inside)."""
    for s, ia, timer, end, eband in ev.runs:
        obs, src = s.obs, s.name
        band, _ = s.band(timer)
        exits = [next((i for i in range(ia + 1, band[-1] + 1)
                       if moved(obs, i) and not in_box(obs[i - 1].pos, box)), None) for box in start_area["_grown"]]
        exit_ = exits[0]
        ns = timed(end.text)
        anchored = exit_ is not None and exit_ == exits[1] and all(exit_ + n in eband for n in ns)
        if anchored:
            firing = [exit_ + n for n in ns if moved(obs, exit_ + n)]
            anchored = bool(firing)
        if anchored:
            p = obs[firing[-1] - 1]
            ev.finish_in.append((p.pos, f"{src}@{p.tick} (timer move @{obs[exit_].tick} + {firing[-1] - exit_})"))
            ev.finish_out += prior(obs, src, firing[0] - 1, firing[0])
            ev.events.setdefault("finish_anchored", 0)
            ev.events["finish_anchored"] += 1
        else:
            fired = [i for i in eband if moved(obs, i)]
            if fired:
                p = obs[fired[-1] - 1]
                ev.finish_in.append((p.pos, f"{src}@{p.tick} (finish chat @{end.tick})"))


def touches(s: Session, i0: int, i1: int, end: Chat | None, reset: Chat | None, ev: Evidence, timer_running: bool):
    """Ground touches (runs of on_ground observations) in obs[i0:i1] and their outcome."""
    i = i0
    while i < i1:
        if not s.obs[i].on_ground:
            i += 1
            continue
        j = i
        while j < i1 and s.obs[j].on_ground:
            j += 1
        o = s.obs[i]
        outcome = "survived"
        if reset is not None and reset.key >= o.key:
            dt = reset.key - o.key
            near = dt < (600e6 if s.kind == "log" else 12)
            if near:
                outcome = ("reset by item (unknown)" if reset.used_item else "killed") if s.kind == "log" else "reset soon after (unknown)"
        if outcome != "survived" and any(t.get("reset") is reset for t in ev.touches):
            outcome = "same reset as the touch before"
        ev.touches.append(dict(reset=reset if outcome != "survived" else None, pos=o.pos, source=f"{s.name}@{o.tick}", ticks=j - i, timer=timer_running, outcome=outcome))
        i = j


# --- box fit -----------------------------------------------------------------------


def hull(points):
    if not points:
        return None
    lo = [min(p[0][k] for p in points) for k in range(3)]
    hi = [max(p[0][k] for p in points) for k in range(3)]
    return lo, hi


def grow(inner, outside):
    """Grow `inner` on all six faces at once by GROW_STEP; stop a face when the next step
    would take in a point of `outside`, or at GROW_MAX. Returns (lo, hi, limited): the
    box, and per face whether it stopped at GROW_MAX rather than at a point. why not
    unbounded there? a face let go to infinity takes in points far along the other axes
    that the growth never reached, so the box would no longer be outside-free."""
    lo, hi = list(inner[0]), list(inner[1])
    free = [[True, True] for _ in range(3)]
    pts = [p[0] for p in outside]
    for p in pts:
        if all(lo[k] <= p[k] <= hi[k] for k in range(3)):
            raise ValueError(f"inner box already holds an outside point {p}")
    steps = int(GROW_MAX / GROW_STEP)
    for _ in range(steps):
        if not any(f for ff in free for f in ff):
            break
        for k in range(3):
            for side in (0, 1):
                if not free[k][side]:
                    continue
                nlo, nhi = list(lo), list(hi)
                if side == 0:
                    nlo[k] -= GROW_STEP
                else:
                    nhi[k] += GROW_STEP
                if any(all(nlo[m] <= p[m] <= nhi[m] for m in range(3)) for p in pts):
                    free[k][side] = False
                else:
                    lo, hi = nlo, nhi
    return lo, hi, free


MAX_DROP = 8  # inside points one contradiction may drop before the fit gives up


def drop_contradicted(inside, outside, suspect: str):
    """Resolve outside points that lie in the hull of the inside points by dropping the
    side `collect` took from before a chat's lag band (`suspect`): returns (inside,
    outside, dropped), dropped as (point, the point it contradicted). why that side? a
    server lag spike delays a chat past its band, so the poses just before the band,
    which `collect` puts on the near side of the rule, were judged after the crossing.
    Perfect ebounces come with lag spikes, so bounce maps have such runs: the timer chat
    late (pre-band poses taken as inside the start area while above it) or the finish
    chat late (pre-band poses taken as outside the finish while in it).
    - "inside" (the start area): per contradicted outside point o, drop the fewest
      inside points that free one face of their hull past o (those on o's far side
      along one axis). Raises if that takes more than MAX_DROP points: then the box
      model, not the lag, is wrong.
    - "outside" (the finish): drop each outside point in the inside hull.
    """
    inside, outside, dropped = list(inside), list(outside), []
    if suspect == "outside":
        lo, hi = hull(inside)
        keep = []
        for o in outside:
            if all(lo[k] <= o[0][k] <= hi[k] for k in range(3)):
                dropped.append((o, (None, "the hull of the inside points")))
            else:
                keep.append(o)
        return inside, keep, dropped
    while True:
        lo, hi = hull(inside)
        bad = next((o for o in outside if all(lo[k] <= o[0][k] <= hi[k] for k in range(3))), None)
        if bad is None:
            return inside, outside, dropped
        cuts = [[p for p in inside if (p[0][k] >= bad[0][k] if side else p[0][k] <= bad[0][k])]
                for k in range(3) for side in (0, 1)]
        cut = min(cuts, key=len)
        if len(cut) > MAX_DROP:
            raise ValueError(f"outside point {bad} is inside the hull of the inside points, and freeing a "
                             f"face takes {len(cut)} of them (more than {MAX_DROP}): not one box")
        ids = {id(p) for p in cut}
        inside = [p for p in inside if id(p) not in ids]
        dropped += [(p, bad) for p in cut]


def region(name: str, inside, outside, note: str, suspect: str | None = None) -> dict:
    """The region's bracket from its evidence. `suspect` ("inside" or "outside"): the
    side whose points may be lag-misjudged (`drop_contradicted`); None: a contradiction
    raises."""
    dropped = []
    if suspect:
        inside, outside, dropped = drop_contradicted(inside, outside, suspect)
    if dropped:
        note += (f" {len(dropped)} {suspect} points were dropped as contradicted (a chat delayed past its "
                 "lag band; `drop_contradicted`), listed in evidence.dropped.")
    inner = hull(inside)
    olo, ohi, limited = grow(inner, outside)
    wlo, whi, faces = [], [], {}
    for k, ax in enumerate("xyz"):
        for side, (iv, ov, w, sign) in enumerate(((inner[0][k], olo[k], wlo, -1), (inner[1][k], ohi[k], whi, 1))):
            face = f"{ax}_{'min' if side == 0 else 'max'}"
            if limited[k][side]:
                w.append(iv + sign * 1.0)
                faces[face] = "assumed"
            else:
                lo_, hi_ = min(iv, ov), max(iv, ov)
                whole = list(range(math.ceil(lo_), math.floor(hi_) + 1))
                w.append(float(whole[0]) if len(whole) == 1 else (iv + ov) / 2)
                faces[face] = "fitted"
    status = "fitted" if all(v == "fitted" for v in faces.values()) else "provisional"
    print(f"{name}: inside hull {inner}, grown to {olo} {ohi}")
    return dict(
        # for this fit only, not written. why? a fast run can leave a face open, and a move that depends on it can't anchor
        _grown=({"min": inner[0], "max": inner[1]}, {"min": olo, "max": ohi}),
        working={"min": wlo, "max": whi},
        faces=faces, status=status, note=note,
        evidence={"inside": len(inside), "outside": len(outside),
                  "dropped": [dict(pos=[round(v, 3) for v in p[0]], source=p[1], against=o[1])
                              for p, o in dropped]},
    )


def near(points, box, margin=1.0):
    lo, hi = box
    return [p for p in points if all(lo[k] - margin <= p[0][k] <= hi[k] + margin for k in range(3))]


# --- boosters ---------------------------------------------------------------------



def fit_boosters(cfg: dict) -> tuple[list[dict], dict]:
    """The course's boosters (format above) and their sources, from boosters.py's
    classification of the entry's booster logs and replays."""
    sessions = boosters.course_sessions(cfg)
    out = []
    for spec in cfg["boosters"]:
        inside, outside, delays, usual = [], [], Counter(), set()
        for s, bs in sessions:
            i, o = boosters.booster_points(s, bs, spec["speed"], spec["search"])
            inside += i
            outside += o
            d = Counter(b.delay for b in bs if b.speed == spec["speed"] and boosters.in_box(b.move.pos, spec["search"]))
            delays.update(d)
            if d:  # the session's commonest delay over all its boosts: the phase is the session's
                usual.add(Counter(b.delay for b in bs).most_common(1)[0][0])
        # an exit inside the hull of the boosted moves is a sure miss, not a face
        h = hull(inside)
        conflicts = [p for p in outside if all(h[0][k] <= p[0][k] <= h[1][k] for k in range(3))]
        outside = [p for p in outside if p not in conflicts]
        reg = region(spec["name"], inside, outside,
                     "Inside: every move a boost carried the rotation of; outside: the move after a visit's "
                     f"last boost when that is {boosters.SETTLE} or more ticks after its first.")
        del reg["_grown"]
        box = (reg["working"]["min"], reg["working"]["max"])
        inner = hull(inside)
        lags, maybe, grounded, misses, never = Counter(), Counter(), Counter(), [], 0
        for s, bs in sessions:
            st = boosters.visit_stats(s, bs, box, inner, spec["speed"])
            lags.update(st["lags"])
            maybe.update(st["maybe"])
            grounded.update(st["grounded"])
            misses += st["misses"]
            never += st["never"]
        n = sum(delays.values())
        out.append(dict(
            name=spec["name"], speed=spec["speed"], region=reg,
            inner={"min": inner[0], "max": inner[1]}, delays=sorted(usual),
            entry=max(lags, default=0), settle=boosters.SETTLE, status="provisional",
            note=(spec.get("note", "") + ". " if spec.get("note") else "") +
                 "Which of a visit's maybe ticks boost isn't a function of the moves the server saw (boosters.py). "
                 "The delays are each source's commonest (over all its boosts); the others are lag. Visits with a move "
                 "on the ground follow neither entry nor settle (standing in the gold ring boosted every 10-25 ticks).",
            evidence=dict(boosts=n, delays={str(k): v for k, v in sorted(delays.items())},
                          entry_lag={str(k): v for k, v in sorted(lags.items())},
                          maybe_ticks={"boosted": maybe[True], "not": maybe[False]},
                          sure_misses=misses, exits_inside_hull=[src for _, src in conflicts],
                          airborne_visits_without_boost=never,
                          grounded_visits={"with_boosts": grounded["boosts"], "without": grounded["none"]}),
        ))
    srcs = {"logs": [{"name": n, "sha256": sha256_file(LOGS / n)} for n in cfg.get("booster_logs", [])],
            "replays": [{"name": n, "sha256": sha256_file(REPLAYS / n)} for n in cfg.get("booster_replays", [])],
            "tool": "fit_course.py --boosters-into"}
    return out, srcs


def report_boosters(bs: list[dict]):
    for b in bs:
        r, e = b["region"], b["evidence"]
        print(f"booster {b['name']} speed {b['speed']}: delays {b['delays']} entry {b['entry']} settle {b['settle']}")
        for k in ("working",):
            print(f"  {k:8s} min {[round(x, 3) for x in r[k]['min']]}  max {[round(x, 3) for x in r[k]['max']]}")
        print("  faces", r["faces"])
        print("  evidence", {k: v for k, v in e.items()})


# --- main --------------------------------------------------------------------------


START: tuple[float, float, float] = (0.0, 0.0, 0.0)


def read_tape(path: Path):
    header, rows = {}, []
    for line in path.read_text().splitlines():
        data = line.split("#", 1)[0].strip()
        if not data:
            continue
        if "=" in data:
            k, v = data.split("=", 1)
            header[k] = v.strip()
        else:
            rows.append(data.split())
    return header, rows


def git_state() -> tuple[str, bool]:
    try:
        commit = subprocess.run(["git", "-C", str(ROOT), "rev-parse", "HEAD"], capture_output=True, text=True,
                                check=True).stdout.strip()
        dirty = bool(subprocess.run(["git", "-C", str(ROOT), "status", "--porcelain"], capture_output=True,
                                    text=True, check=True).stdout.strip())
        return commit, dirty
    except (OSError, subprocess.CalledProcessError):
        return "unknown", True


def world_header(path: Path) -> dict:
    with gzip.open(path, "rb") as f:
        return json.loads(f.readline())


def main(argv=None):
    global START
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("course", choices=sorted(COURSES))
    ap.add_argument("-o", "--out")
    ap.add_argument("--world", help="world file (default: the course's)")
    ap.add_argument("--tape", help="tape (default: the course's)")
    ap.add_argument("--boosters-into", metavar="COURSE.json", help="fit only the boosters, into this course file")
    args = ap.parse_args(argv)
    cfg = COURSES[args.course]
    if args.boosters_into:
        path = Path(args.boosters_into)
        course = json.loads(path.read_text())
        course["boosters"], srcs = fit_boosters(cfg)
        commit, dirty = git_state()
        course["fitted_from"]["boosters"] = {**srcs, "commit": commit, "dirty": dirty, "fitted_at": datetime.datetime.now()
                                             .astimezone().strftime("%Y-%m-%d %H:%M:%S %Z")}
        path.write_text(json.dumps(course, indent=1) + "\n")
        report_boosters(course["boosters"])
        print(f"wrote boosters into {path}")
        return
    if not args.out:
        ap.error("-o is required")
    out = Path(args.out).resolve()
    tape_path = ROOT / (args.tape or cfg["tape"])
    world_path = (Path(args.world) if args.world else ROOT / cfg["world"]).resolve()
    header, rows = read_tape(tape_path)
    s = header["start"].split()
    unpack = lambda h, f: struct.unpack(f, bytes.fromhex(h))[0]  # noqa: E731
    START = tuple(unpack(h, ">d") for h in s[:3])

    sessions, srcs = [], {"replays": [], "logs": []}
    for name in cfg["replays"]:
        print(f"replay {name}", file=sys.stderr, flush=True)
        sessions.append(replay_session(name, cfg["dimension"]))
        srcs["replays"].append({"name": name, "sha256": sha256_file(replay_path(name))})
    for name, rep in cfg["logs"].items():
        print(f"log {name}", file=sys.stderr, flush=True)
        sessions.append(log_session(name, cfg["dimension"]))
        srcs["logs"].append({"name": name, "sha256": sha256_file(LOGS / name), "same_session_as": rep})
    ev = Evidence()
    for sess in sessions:
        collect(sess, ev)

    start_area = region("start_area", ev.start_in, ev.start_out,
                        "Timer starts on a move that changes the block from a pose outside. Inside: the poses "
                        "before block-changing moves before each timer start, and in attempts that never started "
                        "it; outside: the pose before each timer start's latest block-changing band move.",
                        suspect="inside")
    timed_finishes(ev, start_area)
    del start_area["_grown"]
    finish = region("finish", ev.finish_in, ev.finish_out,
                    "Finish on a move that changes the block from a pose inside, timer running. Inside: the "
                    "pose before each finish's latest block-changing band move, or its timer-anchored move; "
                    "runs that all approach one way leave the faces they don't reach assumed; "
                    "outside: the poses before block-changing moves with the timer running before a finish "
                    "or attempt end.", suspect="outside")
    del finish["_grown"]
    for name, reg in (("start_area", start_area), ("finish", finish)):
        for face, (value, why) in cfg.get("face_overrides", {}).get(name, {}).items():
            axis, side = "xyz".index(face[0]), "min" if face.endswith("min") else "max"
            reg["working"][side][axis] = value
            reg["faces"][face] = "override"
            reg["status"] = "provisional"
            reg["note"] += f" {face} is set by hand to {value}: {why}"
    for name, reg in (("start_area", start_area), ("finish", finish)):
        extra = cfg.get("region_also", {}).get(name, [])
        if extra:
            reg["also"] = []
            for faces, why in extra:
                box = {"min": list(reg["working"]["min"]), "max": list(reg["working"]["max"])}
                for face, value in faces.items():
                    box["min" if face.endswith("min") else "max"]["xyz".index(face[0])] = value
                reg["also"].append(box)
            reg["note"] += " Also boxes (region_also): " + "; ".join(why for _, why in extra) + "."
    allowed_touch = [t for t in ev.touches if not t["timer"]]
    run_touch = [t for t in ev.touches if t["timer"]]
    kills = [t for t in run_touch if t["outcome"] == "killed"]
    survived = [t for t in run_touch if t["outcome"] == "survived"]
    ground = dict(
        event="any",
        when={"and": [{"field": "on_ground"}, {"not": {"in": "start_area"}}, {"not": {"in": "finish"}}]},
        after="timer_start", until="finish", status="provisional", grace=GRACE,
        note=("Any ground touch outside the start area and the finish kills, unless a pose reaches the finish "
              "within the grace's ticks (see GRACE in fit_course.py). Logged touches with the "
              f"timer running: {len(kills)} killed (reset with no item use, arriving with the glide-off), "
              f"{len(survived)} survived; a touch kills at the next 5-tick server check unless the "
              "server has a move inside the finish, or has the player gliding again, by then (see GRACE). "
              "Touches before the timer start (start area) never killed or started the timer."),
        evidence={"killed": [dict(pos=[round(v, 3) for v in t["pos"]], source=t["source"], ticks=t["ticks"]) for t in kills],
                  "survived": [dict(pos=[round(v, 3) for v in t["pos"]], source=t["source"], ticks=t["ticks"]) for t in survived],
                  "unknown": len(run_touch) - len(kills) - len(survived),
                  "start_area_touches": len(allowed_touch)},
    )
    wh = world_header(world_path)
    commit, dirty = git_state()
    glide_tick = int(header["glide_tick"])
    course = {
        "format": "etas-course", "version": 4, "name": args.course, "dimension": cfg["dimension"],
        "world": {"path": str(world_path.relative_to(out.parent)) if world_path.is_relative_to(out.parent)
                  else str(world_path), "content_sha256": wh["content_sha256"], "extract": cfg["world_extract"]},
        "fitted_from": {**srcs, "excluded": [{"name": k, "why": v} for k, v in cfg["excluded"].items()],
                        "tool": "fit_course.py", "commit": commit, "dirty": dirty,
                        "fitted_at": datetime.datetime.now().astimezone().strftime("%Y-%m-%d %H:%M:%S %Z")},
        "observation": {
            "tick_chat_lag": [2, 3],
            "note": ("Logged sessions (2026-10-20, ~70-85 ms round trip): a timer chat on tape tick C answers "
                     f"the move of C-3 or C-2; replays without a log are fitted with {list(REPLAY_LAG)}."),
            "sessions": ev.lag,
        },
        "start": {
            "source": {"path": cfg["tape"], "sha256": sha256_file(tape_path)},
            "pose": s[:5],
            "inputs": [[r[1], r[2], r[3]] for r in rows[:glide_tick]],
            "glide_tick": glide_tick, "timer_tick": int(header["timer_tick"]),
            "finish_tick": int(header["finish_tick"]), "finish_text": header["finish_text"],
        },
        "regions": {"start_area": start_area, "finish": finish},
        "rules": {
            "timer_start": dict(event="moved", when={"not": {"in": "start_area"}}, after="start",
                                status=start_area["status"], note="see regions.start_area",
                                evidence={"timer_starts": ev.events["timer"], "attempts": ev.events["attempts"]}),
            "finish": dict(event="moved", when={"in": "finish"}, after="timer_start", status=finish["status"],
                           note="see regions.finish", evidence={"finishes": ev.events["finish"]}),
            "kill": [dict(name="ground", **ground)],
        },
        "ground_allowed": ["start_area"],
        "boosters": [],
    }
    if cfg.get("boosters"):
        course["boosters"], course["fitted_from"]["boosters"] = fit_boosters(cfg)
        report_boosters(course["boosters"])
    out.write_text(json.dumps(course, indent=1) + "\n")
    # report
    for name, r in course["regions"].items():
        print(f"{name}: {r['status']}  inside {r['evidence']['inside']}, outside {r['evidence']['outside']}")
        for k in ("working",):
            print(f"  {k:8s} min {r[k]['min']}  max {r[k]['max']}")
        print("  faces", r["faces"])
    print(f"events: {ev.events}")
    print(f"ground touches: {len(allowed_touch)} before the timer, timer running: {len(kills)} killed, "
          f"{len(survived)} survived, {len(run_touch) - len(kills) - len(survived)} unknown")
    for t in run_touch:
        print(f"  {t['outcome']:28s} {t['source']:40s} ticks {t['ticks']} pos {tuple(round(v, 2) for v in t['pos'])}")
    for l in ev.lag:
        print(f"lag {l['session']}: {l['note']}")
    print(f"wrote {out}")


if __name__ == "__main__":
    main()
