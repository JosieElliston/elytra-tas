# Value-weighted population refinement

Notes recorded 2026-11-07 22:17:55 EST. Implementation: `src/bin/routes/density.rs`.

This refines the [broad forward population](README-population.md) by spending more
local search budget near valuable empirical entrance states, then retaining more
density there. It continues to derive every entrance from an actual previous exit.
No player actions or startup changes are made.

## Empirical suffix values

The value samples come from the 24 verified globally optimized flights generated
by the broad pass, plus four incumbent flights, one for each unchanged start.
The latter recover valuable regions absent from the broad pass, including the
recorded 16.38 entry. This uses 28 guide flights, not the 302-flight bank.
Incumbents are proposal guides and value observations, not reserved prefix slots.

At each cut, record each guide's first tick-end state beyond the cut and the number
of controls remaining. The value at a new state is the inverse-distance weighted
mean of its three nearest samples plus two ticks per normalized nearest distance.
Distances use position scales `[1.5, 3, 3]` and velocity scales `[0.25, 0.25, 0.25]`.
These are actual optimized states paired with their own suffixes; optimized finish
costs are never attached to the old, unoptimized construction states.

Entrance rank is elapsed prefix ticks plus estimated suffix ticks, with a one- or
two-tick offset for the observed timer-start phase. This is a ranking heuristic,
not a feasibility certificate or calibrated lower bound. At the final gate the
suffix value is zero. The construction goal remains x=495.

## Adaptive search and propagation

Each entrance gets the aligned guide and three broad painted proposals, regardless
of value. About a quarter of the entrance population also gets free-space lattice search.
There are four additional small-neighborhood sketch slots per entrance on average,
allocated by weight `0.05 + exp(-(rank - best_rank)/8)`, with a cap of 16 per
entrance. Thus low-value entrances retain exploration, while valuable entrances
receive more local trials. The allocation preserves its total integer budget.

The additional sketches use bends and endpoint shifts of 0.5, 1, and 2 blocks,
forward-velocity target changes up to 0.12 blocks/tick, and small lead/pitch input
perturbations. They never perturb the actual entrance state. Every proposal is
solved by DDP with the existing collision and corridor checks.

Three quarters of the propagated population favor low estimated finish time, with
a soft local crowding penalty and near-duplicate rejection. The remaining quarter
preserves farthest-first local geometry and exit-state coverage. There are no
start-ancestry quotas. Predecessors remain exact state-matching links.

Reconstructed complete seeds receive the same unrestricted full-map optimization
and faithful tracking/port verification as the broad pass. The best gets four
additional refinement rounds. Existing fast flights remain available separately;
matching an incumbent time is not evidence of finding a new basin.

## Reproduce

From the repository root:

```sh
RAYON_NUM_THREADS=6 cargo run --release --manifest-path solver/Cargo.toml -p canyon --bin routes -- full-population-density 48
POPULATION_OUTPUT=population-density RAYON_NUM_THREADS=2 cargo run --release --manifest-path solver/Cargo.toml -p canyon --bin routes -- full-population-render
python3 solver/courses/canyon/pack_population.py population-density
```

`POPULATION_RESUME=1` resumes a density search from its last saved cut. Artifacts
are separate under `runs/population-density/`, preserving the broad experiment.
`POPULATION_OUTPUT` can select another output directory. The prior 28 value guides
are fixed for this pass; the current output's complete trials do not feed their
own suffix values during construction.

Artifacts additionally include `value-samples.json`, `method.json`, per-entrance
estimated finish ranks and extra sketch budgets in `construction.json`, and the
estimated finish rank of every candidate in the compressed stage archives. The
viewer plots proposal budget against entrance value and compares verified times
with the preceding broad pass.

## Results

Completed 2026-11-07 22:24:22 EST. The pass produced **5,006 feasible local solves**,
48 complete generic seeds, and **47/48 faithfully verified full-map refinements**.
All 672 saved predecessor joins match exactly in position and velocity. The one
rejected candidate, `refined_046`, had clean tracking but never entered the finish
in faithful replay; it is excluded from the shared verified bank.

Verified global-refinement times have median **328 ticks**, versus **351 ticks**
for the preceding broad pass. The polished best is **326 ticks / 16.30 s**,
325.855117 generic ticks, from the recorded 16.38 start. It has no post-entry
contacts, unsupported event, or course-verification failures. This uses the
conservative x=495 objective; no nearer-finish-face optimization was applied.
The previous overall 325-tick flight remains faster. The starting mixture changes
in this comparison, so 339 → 326 is not a new within-start basin improvement.

The fast ancestry stays represented at every cut and supplies all 48 final seeds.
It receives 8 extra first-segment sketches, versus 2 for the original entry, 4 for
the earlier-drop entry, and 2 for the higher exit. At the entrance to the bridge
segment, the best-valued quartile gets an average **6.58** extra sketches versus
**0.33** for the worst quartile; all entrances also get four base sketches (one aligned and three broad). The extra budget totals 192 sketches there, with no ancestry quota.

At x=330, 22 of the 48 retained local routes pass within 0.2 blocks of terrain;
at x=464, 19 do. The broad pass had 13 and 7 respectively. These counts include
any terrain contact neighborhood along the segment and are not opening classes.
The remaining population retains high or wide alternatives.

The verified refinements and polished best add 48 flights to the shared bank,
which now contains 350 verified tapes. The cut-by-cut completed-flight viewer
includes them. Its display geometry is now losslessly delta-encoded before gzip
to keep the larger pool small enough to show inline; the existing 0.65-pixel
display simplification and all flight plans are unchanged. All 10,500 encoded
display curves passed an exact integer-coordinate round-trip check.

`runs/population-density/audit.json` records the counts, rejected candidate,
proposal-allocation statistics, and best verified result. `explorer.html` exposes
the per-cut budgets, empirical exits, maps, and verified-time comparison.
