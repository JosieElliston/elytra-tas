# Canyon segments between obstacle complexes

This experiment follows [the initial route-seed search](README-routes.md), moving
segment ends into gaps and keeping opening constraints inside the segments. The
implementation is `src/bin/routes/segments.rs`, invoked by the `routes` binary.

## Construction

The starting state and first 60 opening-patch sequences are the same as the earlier
experiment: the baseline's first state past x=40, and the manifest in
`runs/routes/search.json`. Beam prefixes supply sketches and one additional input
seed; the new method constructs flights through those sketches rather than
requiring their exact boundary states.

1. Scan the baseline from x=45 through 155 for obstacle clearance. Within four
   chosen search bands, maximize the minimum point clearance along a +/-3-block
   longitudinal neighborhood. These are local choices along this reference,
   not a geometric decomposition of all free space.
2. Render six-block collision slabs through the selected cuts. The selected cuts
   are x=54, 85, 113, and 145. Their neighborhood clearances are respectively
   4.72, 1.21, 4.61, and at least 8 blocks (the query cap). The first interior gap
   is narrower than a hallway. An initial open approach segment runs x=40..54.
3. For each segment, generate pursuit inputs at lookaheads 6 and 12 blocks and
   pitches 0, 20, and 45 degrees, plus resampled beam controls. Simulate through
   walls for initialization; ghost-wall DDP then enforces the actual L-move
   collision constraints.
4. End at a broad crossing region, four blocks either side of the sketch in y/z,
   with a heuristic terminal value over position and velocity. Its components
   price inverse forward speed and mismatch from the sketch; two transverse
   velocity weights, 0.5 and 3, produce the two trials per opening sequence.
   This is not a value function fitted from suffix solves. Tick phase is ignored.
5. Keep up to six distinct exits per boundary, binned at 0.75 blocks in y/z and
   0.15 blocks/tick in velocity. Construct each next segment from the actual
   previous state, so these joins obey the dynamics without interpolation.
6. Preserve the old broad patch masks at x=75, 94, 110, 125 as *internal* route
   constraints. The masks allow each 4-block patch plus a 1-block pad on either
   side. They distinguish local regimes; they are not topological opening labels.
7. Attach downstream using an overlapping solve starting near x=85, or retrying
   from x=54 or x=40. It can move the intermediate crossings, subject to the
   selected masks. Only the baseline position near x=205 is pinned; velocity is
   free. Try horizons on either side of the seed's duration. The remaining suffix
   uses the existing position-only construction near x=270, 350, and 430, then
   the finish gate. Try other retained exits if a suffix fails.
8. Remove the masks and intermediate pins, run the same three-round sliding-window
   and whole-course time optimizer, track with the faithful model, and verify with
   `port`. Polish the best verified result for another three rounds.

An early pilot pinned all six state coordinates near x=205 and failed to attach
any of eight trials. That requirement can demand recovering an unavailable
height/speed budget. A second pilot froze the entry at x=54 and tried only the
first successful bridge, losing alternatives on either side. The final run keeps
the original x=40 entry and retries exits. Pilot artifacts are separate from the
final summary.

## Results

Experiment recorded **2026-11-07 17:46:18 EST**. Both methods tried the same
60 proposal sequences twice, from the same x=40 entry state. The two trials use
different initialization settings between methods, and the new method uses a
larger retained frontier, so this is a recipe comparison rather than a controlled
cut-placement ablation.

| Measurement | Earlier prefix attachment | Open-cut segments |
| --- | ---: | ---: |
| Trials | 120 | 120 |
| Verified full-course flights | 27 | 79 |
| Proposal sequences with a verified flight | 19 | 46 |
| Final obstacle-plane patch sequences | 17 | 35 |
| Near-binding obstacle sets (0.12-block threshold) | 24 | 66 |
| Best generic objective after polish, ticks | 337.008723 | 336.822624 |
| Best verified timer, ticks | 337 | 337 |

The new best is `segment_26_guided`, polished to `segment_best`: 337 timed ticks,
16.85 seconds, with no tracked contacts before finishing. Its generic objective
improves by 0.186098 ticks over the earlier best, but the faithful timer does not
improve. Final patch sequences and obstacle sets are evidence of varied local
constraint regimes, not counts of distinct basins.

The remaining failures were 39 segment-construction failures (18 at x=54..85,
8 at x=85..113, 13 at x=113..145) and two suffix failures. All 81 trials that
completed the local segments found a position-only overlapping bridge. Of the
79 verified flights, 76 used a bridge starting near x=85; one retried from x=54
and two from x=40. Seventeen required trying an exit other than the top-ranked
one. Retaining and retrying exits mattered.

The methods complement each other: the new method succeeds on 30 proposal
sequences the old one missed, while missing three the old one solved. Their union
covers 49 of the 60 proposals, with 106 verified flights indexed together in
`seed-bank.json`. The other 11 are unsolved by these constructions, not proven
infeasible. Their source beam prefixes are already feasible through x=130; losing
one during segment reconstruction is a search failure. Reserving those known
prefixes as fallback frontier members would be a useful coverage safeguard.

Six tests pass, including pursuit heading/lead behavior, internal-only masks, and
retention of velocity alternatives. Scoped strict Clippy passes. The generated
`segment_best.tas` also passes `etas verify`.

## Reproduction and artifacts

From `solver/`, with the previous baseline and search artifacts available:

```sh
RAYON_NUM_THREADS=6 cargo run --release -p canyon --bin routes -- segments 60
cargo test -p canyon --bin routes
cargo clippy --no-deps -p canyon --bin routes -- -D warnings
cargo run --release -p etas -- plan courses/canyon/runs/segments/segment_best.traj.jsonl \
  --course courses/canyon/course.json -o courses/canyon/runs/segments/segment_best.tas
```

`survey` repeats only the clearance scan and cut renders; `segment-render` and
`segment-polish` repeat the corresponding final steps. Results go in
`runs/segments/`, leaving the previous experiment in `runs/routes/`:

- `survey.json`, `cuts.json`, `cuts.png`: sampled clearances and rendered slabs.
- `summary.json`: every opening/potential trial, stage counts, construction times,
  failure stage, and verification results.
- `segment_*_exit*.plan.json`: retained complete local flights before attachment.
  Their `start_tick` is a baseline plan index; full-course plans use recording ticks.
- `segment_*_seed.plan.json`: assembled seeds before time minimization.
- `segment_*.plan.json`, `segment_*.traj.jsonl`: optimized generic and faithful flights.
- `segment_best.plan.json`, `segment_best.traj.jsonl`, `best-result.json`: polished best.
- `segments.png`: reference, selected constructed flights, and open-cut locations.
- `seed-bank.json`: verified flights from both constructors, with relative plan
  and trajectory paths and the source proposal for each.

Saved signatures classify the old obstacle-plane patches, including after global
optimization; they do not encode the new open-cut states. Intermediate frontiers
of trials that fail before the final segment are not saved, but their successful
solve counts are recorded. Generated artifacts are ignored by Git. No plans are
installed or played in Minecraft by this experiment.

## Limits

This tests a construction recipe, not continuity of the actual optimal crossing
value. The terminal potential is smooth by construction but can misrank exits;
the first interior cut still has nearby obstacles. A six-state frontier can lose
the exit needed by a later segment, and DDP can miss feasible controls. Therefore
segment and suffix failures remain heuristic rejections.

The comparison changes several things together: cut placement, pursuit seeds,
retained exits, and overlapping attachment. It does not isolate the benefit of
moving a cut. Reusing the earlier opening proposals also limits discovery to the
regimes that beam search proposed. The next useful test is to reuse successful
suffix controls across nearby exit states and fit the boundary potential from
those solves, keeping multiple velocity alternatives.

[Obstacle-dependent route colors](README-classes.md) provides an interactive view
of the saved proposals, constructed exits, and verified flights by active regime.
