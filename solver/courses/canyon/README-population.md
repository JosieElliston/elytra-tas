# Forward segment populations

Experiment notes recorded 2026-11-07 21:50:11 EST. Implementation: `src/bin/routes/population.rs`.

This replaces the four independent full-prefix beams with one shared empirical
population. It uses the same four observed startbox exits as the preceding
experiment, and only their four rough reference centerlines. It does not read the
106-flight segment bank, the 277-flight full-map bank, or the completed-run census.
Startup inputs and conditional snapshot states are unchanged.

## Propagation and augmentation

At each open cut, the next segment starts from the actual tick-end states of the
preceding selected exits. States are never interpolated, jittered, or invented to
serve as feasible entrances. Each state retains a predecessor link and start
ancestry; those fields do not participate in population selection.

For each entrance:

1. Align the closest of the four sparse centerlines to its position and velocity.
   Carry its position offset through the segment. A velocity offset decays with a
   12-tick time constant while its integrated displacement persists.
2. Search a layered free-space lattice, with five-block x stations, two-block y/z
   spacing, and offsets up to 12 blocks from that aligned guide. Keep six paths
   chosen for geometric spread. Segment clearance is a geometric initializer;
   actual flight constraints are checked by the optimizer.
3. Paint eleven additional routes with interior bends up to ten blocks, endpoint
   shifts up to ten blocks, and forward-velocity target shifts up to 0.3 blocks/tick.
   These change the exit support, unlike the earlier bumps that vanished at both
   segment ends. The entrance state is unchanged.
4. Solve donor-control and pursuit initializers with ghost-wall DDP. Also try a
   deterministic lead/pitch control perturbation for the aligned guide. Temporary
   six-block sketch corridors and crossing windows guide the local optimization.
5. Save every feasible local transition. Select up to 48 exits by alternating
   farthest-first exit-state coverage and current-segment geometry coverage.
   Position scales are two blocks and velocity scales 0.2 blocks/tick. Near
   duplicates do not gain extra weight. One shortest local solution initializes
   selection; cumulative time and earlier geometry have no role.

The result is a coverage-biased empirical sample of reachable exits, not a fitted
probability density. Each retained exit gets the same proposal budget next stage.
No per-start quotas or known complete-flight anchors are used. Start ancestries may
naturally disappear when their exits are redundant or fail to continue.

At the finish, reconstruct all surviving routes by exact state-matching joins.
Use all surviving complete routes for three rounds of unrestricted full-map time
refinement, then faithfully track and port-verify them. The initial construction
finish is x=495; nearer finish-face polishing is not part of this experiment.
The two incomplete-run starts remain conditional snapshots, not playable startup
plans. Generic local feasibility does not establish faithful full-route feasibility.

## Reproduce

From the repository root:

```sh
RAYON_NUM_THREADS=6 cargo run --release --manifest-path solver/Cargo.toml -p canyon --bin routes -- full-population 48
RAYON_NUM_THREADS=2 cargo run --release --manifest-path solver/Cargo.toml -p canyon --bin routes -- full-population-render
python3 solver/courses/canyon/pack_population.py
```

The four bootstrap files must already exist from the earlier start-selection and
baseline work. `POPULATION_RESUME=1` resumes from the saved cut checkpoint.
`full-population-refine COUNT` repeats only full-route refinement with COUNT seeds.

Artifacts under `runs/population/`:

- `stage_NN.jsonl.gz`: every feasible local transition and whether it propagated.
- `nodes.json`: selected transitions and predecessor links, including the four roots.
- `construction.json`: entrances, retained exits, feasible counts, ancestry, and time.
- `complete.json`, `population_*.plan.json`: exactly reconstructed generic flights.
- `summary.json`, `refined_*`: full-map optimized flights and faithful verification.
- `viewer-data.json`, `explorer.html`, `stage_*_{0,1}.png`: perspective routes and
  crossing distributions over renders of the actual map. All feasible local exits
  are plotted; selected local routes and selected exits are emphasized. Start
  ancestry colors are not opening classes. Saved display curves are simplified
  within 0.65 pixels at 900-pixel width; flight plans are unchanged.

The short pilot in `runs/population-pilot/` was stopped after two cuts to correct
guide alignment: it faded entrance offsets back to a recorded centerline. The main
experiment carries those offsets forward.

This is heuristic seed discovery. Lattice resolution and radius, finite local
optimization attempts, and population truncation can miss feasible openings.
The current experiment does not claim exhaustive route classes or a lower bound.

## Results

Completed 2026-11-07 22:03:20 EST. The 14 segments produced **2,773 feasible local
solves**: 1,064 from free-space sketches, 1,005 from painted augmentation, and
704 from aligned guides (including 151 successes from perturbed controls). These
are solve counts, not distinct openings. All 634 saved predecessor joins match
exactly in position and velocity.

The final segment reduced 48 entrances to 29 feasible solves and **24 distinct
complete seeds**. All 24 unrestricted full-map refinements faithfully verified.
Four further refinement rounds on the best produced **339 ticks / 16.95 s**,
339.344959 generic ticks, from the original probe entry. Its faithful replay has
no post-entry contacts, unsupported event, or course-verification failures.
The previous overall best of 325 ticks remains faster; the previous original-entry
best is also faster at 336 ticks. This pass improved exploratory spread, not time.
No nearer-finish-face polish was applied.

At x=330, retained exits occupy 47 two-block y/z cells versus 17 for the preceding
searches pooled across starts. At x=464 the counts are 48 versus 17. Both comparisons
use 48 retained new exits and exclude old anchors. These are actual tick-end
positions on a fixed global grid; they measure spread, not passage coverage.
Of the 48 selected local routes, 13 pass within 0.2 blocks of terrain in the bridge
segment and seven do so in the final x=416..464 segment. Many others fly high or
wide. The map viewer exposes both populations rather than treating all wider
spread as useful obstacle exploration.

The recorded 16.38 ancestry had no selected descendants by x=260. The final
population has two original-entry descendants, four earlier-drop descendants, and
18 higher-exit descendants. Pooling and coverage selection can remove an ancestry
without proving that its other routes are infeasible. In particular, these results
do not exhaust the useful openings available to the fastest start. The current
farthest-first selection emphasizes the fringe of the reachable distribution;
retaining its dense interior as well is an unresolved selection issue.

`runs/population/audit.json` records the counts and verification. Verified new
flights are included by `routes full-bank`; generation still reads only the four
bootstrap references. The existing cut-pool viewer can be regenerated with
`routes full-cuts` and `pack_cutview.py` to inspect the combined collection.
