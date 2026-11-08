# Canyon full-course route pool

Experiment recorded **2026-11-07 18:44:58 EST**. Implementation: `src/bin/routes/fullmap.rs`.
This extends the [first tree experiment](README-segments.md) across the entire
course. No Minecraft actions are taken and no startup inputs are optimized.

## Map inspection and cuts

New side and perspective renders overlay all 141 completed recorded runs, split
into eight map sections. They are in `runs/fullmap/map-survey.png` and
`map_*_{side,perspective}.png`. The reference and recordings are also scanned for
clearance in a ±3-block x neighborhood. These scans use interpolated reference
points, a placement heuristic rather than a swept-flight feasibility test.
Construction itself checks the actual tick's three axis-ordered movement legs.

The first boundary is a startbox exit sample. Downstream cuts are:

| x | Purpose |
| ---: | --- |
| -240 | After the initial open turn, before the first narrow canyon section |
| -150 | Open gap after that section |
| -40 | Gap after the next canyon-wall passage |
| 54 | Approach to the first tree complex |
| 85 | Narrower gap within the tree complex, retained from the earlier experiment |
| 113 | Gap before the branched tree |
| 160 | Open stretch after the first tree complex |
| 203 | Gap between the downstream trees near x=185 and x=215 |
| 235 | Gap before the tree near x=245 |
| 260 | Gap before the bridge and next branches |
| 330 | After the bridge/branch section |
| 416 | Before the final low obstacle section |
| 464 | Low approach to the finish |
| 495 | Initial construction finish; refinement also tries the nearer finish faces |

These are planes across the flight, not fixed crossing positions. x=85 and x=464
are useful subdivisions but have much less clearance than the larger open gaps.
The rendered explorer shows each cut relative to the best route and nearby blocks.

## A few representative starts

`select_starts.py` uses the existing `runs/partition/{completed,incomplete}.jsonl.gz`
census, excluding probes and remote-player states. It requires contiguous local
poses, a gliding airborne crossing of the measured startbox, and clean adjacent
samples. There are 275 eligible exits: 115 completed and 160 incomplete.

Four k-means clusters use position/velocity scales
`[1.5, 1.5, 3, 0.12, 0.12, 0.12]`. This is a practical coverage heuristic, not a
claim that there are four startup regimes. A representative is the nearest
incomplete-run sample to each cluster center. The existing probe entry and recorded
16.38 entry cover two clusters, so only two new representatives are routed:

| Cluster | Members | Incomplete | Representative |
| --- | ---: | ---: | --- |
| 0 | 150 | 89 | Covered by the recorded 16.38 entry |
| 1 | 34 | 21 | `2026-11-02T23_50_07_canyon:lqmbda:23805`, earlier downward exit |
| 2 | 39 | 22 | `2026-10-20T00_16_51_canyon:deftenvy:2839`, higher side exit |
| 3 | 52 | 28 | Covered by the original probe entry |

`runs/fullmap-starts/selected.json` records every representative, its source,
boundary state, cluster counts, and closest completed reference. A local,
contact-free gliding tick's displacement gives its end velocity; the stored replay
poses have seven decimal places. No velocity adjustment is made to improve a start. The two selected snapshots
reproduce their next two recorded poses under the faithful kernel to maximum
errors of 0.00002900 and 0.00000022 blocks (`routes full-start-check`).

The probe and 16.38 experiments retain their original startup input prefixes and
are verified from those prefixes. The two new samples instead start at **conditional
boundary snapshots** assembled from the observed pose, velocity, and rotation.
They do not have reconstructed startup tapes. Verification of these flights is
conditional on that initial state; it does not verify how an actual startup would
reach it. Their actual timer-start predicate is still evaluated by the verifier.

## Route construction

Each stage starts from actual retained exit states at the preceding cut:

1. Select eight geometrically diverse completed/solver sketches and four fast
   recorded completions, avoiding duplicates. Add the best reference for the
   current entry if it is absent.
2. Add eight painted sketches: smooth vertical/lateral bumps of 3–6 blocks,
   vanishing in both position and derivative at the segment ends. These seek
   openings not represented by the recorded paths. A painted sketch can be
   infeasible; it is only an initializer.
3. Try resampled donor controls and pursuit controls toward each sketch. Use
   ghost-wall DDP with six-block y/z corridors at interior eight-block x stations.
   The corridors are artificial route guides, including in open space.
4. End within four blocks of the sketch crossing, with a multilinear heuristic
   potential over position and velocity. It prices inverse forward speed and
   mismatch from the reference velocity. It is not fitted from suffix solves;
   tick phase is ignored by this potential.
5. Keep fast prefixes and prefixes with distinct earlier geometry and exit
   velocities. The history includes samples near the obstacle complexes; a
   matching exit alone does not erase an earlier route choice. Retain 20 new
   prefixes per cut for the wider probe run, 12 for the recorded 16.38 entry, and
   eight for each newly sampled entry.
6. Reserve up to six prefixes from known feasible complete flights. Check both
   their entry and dynamic consistency. The original pool supplies these for the
   probe entry; a rebuilt reference supplies one for the recorded 16.38 entry.
   The two conditional snapshot experiments have no such fallback.
7. At the finish, globally optimize every new final prefix (within that frontier
   limit), plus selected older flights. Remove all sketch corridors, cut windows,
   and terminal potentials. Use three rounds of sliding-window and whole-course
   time refinement, then faithfully track and port-verify the resulting flights.
8. Try the measured finish staircase faces at x=495, 494, 493, and 492, with their
   corresponding z windows. Polish the best verified timer result. All ground and
   collision restrictions remain in force; the narrower finish faces are taken
   from `course.json`.

The recorded 16.38 reference originally landed before the conservative x=495
construction finish. Its baseline repair reopens preceding reaches when the tail
cannot be attached; it does not freeze that low late exit or alter startup inputs.

## Results

| Entry | New complete seeds | Global refinements verified | Finish trials verified | Best timer |
| --- | ---: | ---: | ---: | ---: |
| Original probe exit | 20 | 40/40 | 28/28 | 336 ticks / 16.80 s |
| Recorded 16.38 exit | 12 | 13/13 | 25/28 | 325 ticks / 16.25 s |
| Incomplete: earlier drop | 8 | 7/8 | 23/24 | 332 ticks / 16.60 s |
| Incomplete: higher exit | 8 | 8/8 | 18/24 | 338 ticks / 16.90 s |

All four searches reached every cut. The original probe experiment attempted
13,200 local solves and found 2,153 feasible; the recorded 16.38 entry found
1,882/7,140; the two incomplete-run entries found 866/4,410 and 791/4,410.
The final frontier sizes bound the new-seed counts above; they are not counts
of all feasible routes seen during construction.

The wider probe search did not beat the previous best basin at the conservative
x=495 finish. Its one-tick timer gain (337 → 336) comes from the measured nearer
finish faces. For the recorded 16.38 entry, rebuilding and optimizing its own
reference gave 327.6557 generic ticks; route construction found a different seed
that globally refined from 330.0931 to 325.9482, verifying at 326 ticks at x=495.
The finish-face pass then reached 324.9055 generic ticks and a 325-tick verified
timer. Thus route discovery itself improved this entry, as well as the finish
objective contributing another tick.

The combined `runs/fullmap-bank.json` contains **277 distinct verified control
tapes with entry states**: 177 for the original probe entry (including earlier
experiments), 40 for the recorded 16.38 entry, and 32/28 for the two new samples.
`runs/fullmap-explorer.html` compares the four starts and shows the map sections,
route overlays, cut placements, and construction rates.

The best flight is `runs/fullmap-entry/finish_polished.traj.jsonl`. Its faithful
tracking has no post-entry contacts and no unsupported event; the course verifier
reports timer tick 147, finish tick 472, and no failures. Its startup inputs are
unchanged, with five observed pre-timer server glide-off events replayed from the
source recording. `etas plan` correctly refuses to convert that record directly
into a playable plan: server events need reaction-based startup reconstruction.
That work is outside this pass. The original probe entry's 336-tick result does
convert to `runs/fullmap-wide/best.tas` and passes verification.

The sampled-start results are conditional snapshot flights, not playback plans.
The higher exit does not win despite its extra height; these local solves do
not establish the best achievable time for that entry. All reported
timers are simulated under the current provisional course predicates, not new
measurements on EMC.

## Reproduction

Run from `solver/` unless otherwise noted:

```sh
RAYON_NUM_THREADS=6 cargo run --release -p canyon --bin routes -- full-survey
FULLMAP_OUTPUT=fullmap-wide RAYON_NUM_THREADS=6 cargo run --release -p canyon --bin routes -- fullmap 20
FULLMAP_OUTPUT=fullmap-entry FULLMAP_ENTRY=lqmbda RAYON_NUM_THREADS=4 cargo run --release -p canyon --bin routes -- fullmap 12
```

Then, from the repository root, select the two additional samples:

```sh
python3 solver/courses/canyon/select_starts.py
```

Back in `solver/`:

```sh
FULLMAP_OUTPUT=fullmap-sample_1 FULLMAP_ENTRY=sample_1 RAYON_NUM_THREADS=3 cargo run --release -p canyon --bin routes -- fullmap 8
FULLMAP_OUTPUT=fullmap-sample_2 FULLMAP_ENTRY=sample_2 RAYON_NUM_THREADS=3 cargo run --release -p canyon --bin routes -- fullmap 8
```

For each experiment, keep the same `FULLMAP_OUTPUT` and `FULLMAP_ENTRY` and run
`full-finish 6`, then `full-render`. `full-optimize COUNT` repeats only global
refinement from `completed-seeds.json`. Finally, `routes full-bank` collects
verified tapes and entry states into `runs/fullmap-bank.json` and combines rendered
cohorts into `runs/fullmap-explorer.html`. Run
`python3 solver/courses/canyon/pack_fullmap.py` from the repository root to create
compact display images for the combined explorer; original PNGs are retained.

The first `runs/fullmap/` pass is a narrower pilot retained separately. It used
extreme recorded sketches without the wider painted/fast-recorded mixture.
It produced nine new complete generic seeds and 24 verified refinements, but
no improvement over the previous 337-tick result at x=495. Trying the measured
finish faces reduced its best verified timer to 336 ticks.

Artifacts per experiment:

- `cuts.json`, `construction.json`: entry, cut planes, each stage's attempted and
  feasible solve counts, retained paths, parents, choices, and actual exit states.
- `cut*.plan.json`, `anchor*.plan.json`: retained generic prefixes from the entry.
- `completed-seeds.json`: complete generic seeds, including provenance and inputs.
- `summary.json`, `full_*.plan.json`, `full_*.traj.jsonl`: global results and
  verification. New route labels are proposal provenance, not equivalence classes.
- `finish-summary.json`, `finish_*.{plan.json,traj.jsonl}`: finish-face trials.
- `overall-best.json`: best verified timer after finish-face refinement.
- `routes.png`, `routes_*.png`, `overview.png`, `explorer.html`: world renders,
  verified route overlays, cuts, and construction statistics.

Counts of saved control tapes are not counts of distinct basins. This search can
miss openings absent from its sketches and painted bumps, or lose a needed exit
when pruning the frontier. It restricts proposals to forward x-monotone sketches
and a finite region around them. It is seed discovery, not an exhaustive route
enumeration or an optimality bound. Improvements between entry cohorts mix entry
quality and route choice; only within-entry comparisons isolate the latter.

## Pool near each cut

Generated 2026-11-07 18:53:10 EST.
`runs/cut-pool/explorer.html` shows all 277 verified bank entries around every
cut, with a clickable overview of all 15 boundaries (startbox, 13 interior
planes, and the finish). Select a start sample, isolate an individual flight,
or switch between local perspective and crossing-position views. Colors identify
start samples, and gold highlights the fastest saved flight in the selected pool.
All 277 flights have a boundary point at every cut.

The plotted curves use the actual axis-ordered generic movement legs, rather than
straight chords between tick states. The pool consists of verified completed
flights; retained construction prefixes are not included. At the finish, each
flight is projected at its first entry into the measured finish-region union,
including the nearer x=492..494 faces. Startbox points use each flight's own
initial boundary state. Those two views are not sections through one fixed plane.
The startbox collision view uses a 12-block slab; interior/finish sections use a
one-block slab around the displayed x coordinate. Paths are drawn over the world
for visibility, so their occlusion is intentionally disabled.

Reproduce from `solver/` with `cargo run --release -p canyon --bin routes -- full-cuts`,
then from the repository root run `python3 solver/courses/canyon/pack_cutview.py`.
Original map backgrounds and projected data remain in `runs/cut-pool/`. Display
curves are simplified within 0.65 pixels at 900-pixel width and coordinates rounded
to half-pixels to fit the inline viewer; saved plans and verification are unchanged.
