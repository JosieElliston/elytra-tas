# Canyon route seeds

Experiment recorded **2026-11-07 17:18:11 EST**.

`src/bin/routes.rs` tries boundary-based basin discovery on the tall-tree stretch,
then releases the boundary restrictions for full-course time optimization. This is
a seed generator, not a lower-bound calculation or an exhaustive route enumeration.

## Procedure

1. Rebuild `runs/probe_base.traj.jsonl` under the generic kernel, with fixed-state
   reaches through the recording every 35 ticks. This input is the repaired
   `deftenvy_18.34.tas` flight produced by `probe`. Freeze the prefix through tick 38,
   immediately before the modeled timer start, and optimize to the finish gate.
2. Branch two-tick held controls from the baseline's first state past x=40 to x=130.
   Each tick checks all three legs of the L move against actual collision boxes and
   movement hazards. Reject uncovered states. Use seven leads and six pitches.
3. At x=75, 94, 110, 125, classify the crossing into 4-by-4-block y/z patches. Use
   Minecraft's move order for the crossing point. Keep velocity alternatives within
   each patch sequence, with a 1,200-state beam and per-sequence quotas. Before the
   first boundary, use a projected crossing patch to preserve alternatives.
4. Rank with a cheap continuation score: estimated time toward x=180 plus quadratic
   transverse position/velocity mismatch from the baseline. Keep one completed
   prefix per patch sequence, up to 160.
5. Locally refine selected prefixes under temporary masks around their crossing
   patches. Each mask allows the 4-block patch plus a 1-block pad on each side. A
   32-node terminal value table prices position and velocity at x=130; tick phase
   is ignored. Try the original control horizon and a horizon three ticks longer.
   If this fails, retain the raw beam prefix as a fallback.
6. Attach the prefix by reaching baseline positions near x=190, 270, 350, 430 with
   velocity free, then solve to the finish. Those position pins are construction
   aids and are removed afterward. Failed attachment is a heuristic rejection.
7. Optimize the assembled full course with sliding fixed-state reaches of 30, 60,
   120, 240 ticks and whole-course gate solves, up to three rounds. This uses
   Academy's window/whole-solve approach, without its fractional carry, smoothing,
   collision-model continuation, or server-copy constraints.
8. Track under the faithful kernel, replay with `port`, and run `verify`. Save
   failures as well as successes. Give the unmodified baseline the same additional
   optimization budget as a control; finally polish the best route and control.

The generic finish objective crosses x=495 with -7.8 <= y <= 4.5 and
34.4 <= z <= 54.6. `verify` judges the actual course predicates, including the
following block-changing move. The current course regions remain provisional.

## Results

The final beam expanded 833,028 held-control primitives, rejected 263,131 for
collision/coverage/speed, and retained 88 distinct patch sequences. The first 60
sequences were tried at both local horizons:

| Result | Count |
| --- | ---: |
| Local timing attempts | 120 |
| Masked local solve succeeded | 37 |
| Raw beam fallback used | 83 |
| Continuation construction failed | 93 |
| Full-course refinement and verification passed | 27 |
| Distinct final crossing-patch sequences among verified flights | 17 |

All 27 successful trials have distinct control tapes. The 17 final patch sequences
are **not 17 proven basins**: patch boundaries can subdivide one opening, and
separate local schedules can share a patch sequence. Near-binding obstacle sets
also differ (24 sets at a 0.12-block clearance threshold), which is evidence of
different local constraint regimes, not a topological classification.

| Flight | Generic finish objective, ticks | Verified timed ticks |
| --- | ---: | ---: |
| Baseline after initial optimization | 337.375295 | 337 |
| Matched control, including final polish | 337.373426 | 337 |
| Best discovered seed, including final polish | 337.008723 | 337 |

The best is `route_08_3`, polished to `best`. It improves the generic objective by
0.364703 ticks but does not improve the verified whole-tick time: both it and the
control predict 16.85 seconds. This is a comparison with the same fixed deftenvy
prefix, not a comparison against lqmbda's 16.38 recording and its different start.

At x=75 and x=94, the best flight is about 0.7 and 1.0 blocks farther toward -z
than the control, at similar heights. Its only obstacle within 0.12 blocks over
x=40..140 is at (125, 53, 54); the control also approaches several obstacles around
the first tree and fence. Several slower flights retain more distant passages.

The best trajectory and generated `best.tas` both pass `etas verify`, with no
contacts before the finish. The saved tail hits a wall after finishing. The plan
includes the start bounce reaction. Nothing was installed or played in Minecraft.

## Reproduce and inspect

From `solver/`, after generating `courses/canyon/runs/probe_base.traj.jsonl` with
the existing `probe` binary:

```sh
RAYON_NUM_THREADS=6 cargo run --release -p canyon --bin routes -- all 60
cargo test -p canyon --bin routes
cargo run --release -p etas -- plan courses/canyon/runs/routes/best.traj.jsonl \
  --course courses/canyon/course.json -o courses/canyon/runs/routes/best.tas
```

Individual phases are `baseline`, `search`, `refine COUNT`, `control`, `polish`,
and `render`. `--help` prints the binary's module documentation.

Outputs in `runs/routes/`:

- `search.json`: beam counts, boundary coordinates, candidate scores and patches.
- `beam_*.plan.json`: coarse prefixes; their `start_tick` is a **baseline plan
  index**, while full-course plans use a **recording tick**.
- `seed_*.plan.json`, `route_*.plan.json`: assembled and globally refined plans.
- `summary.json`: every attempted passage/timing pair, including failures.
- `best-result.json`, `control_polished-result.json`: final measurements.
- `best.traj.jsonl`, `best.tas`: port replay and verified playback plan.
- `crossings.png`: collision cross sections; orange beam crossings, cyan initial
  baseline, magenta polished best. Blocks shown are a one-block slab, not inflated
  player-space obstacles.
- `seeds.png`: selected coarse prefixes and baseline/best in an oblique map view.

The first pilot's artifacts remain in `runs/routes-pilot/`; its boundary positions
and tracking settings differ, so its numbers should not be combined with the final
run. Generated run artifacts are ignored by Git; this note and the experiment code
are tracked source material.

## What this trial suggests

Cheap boundary search can expose different constraint schedules and return valid
full-course seeds. The weak link is continuation: 93 of 120 attempts could not be
attached, so this run does not establish that those passages are bad. The terminal
score should next be fitted from actual suffix solves, retaining several exit
velocities per opening. Also test earlier entry states and a geometric opening
classification; this run explores only a neighborhood of one fixed entry flight.

Three tests pass: swept collisions that endpoint checks miss, rejection of unknown
coverage/nonfinite states, and axis-order-dependent boundary crossings. Strict
Clippy passes for this binary with `--no-deps`; including dependencies encounters
existing warnings in shared solver code.

## Follow-up

[Open-cut segment construction](README-segments.md) reuses these proposals with
pursuit/DDP segments and overlapping joins. It records a separate comparison and
indexes the successful flights from both methods together.
