# Speedchecker

Extracted on 2026-11-07 23:53:24 EST from every local and foreign Flashback recording
available in this workspace. Dimension: `minecraft:cespeedchecker`.

81 completed runs: lqmbda 58 (best 6.720 s), sonicpineapple 20 (best 6.480 s),
deftenvy 3 (best 7.240 s). Completion comes from the local player's server messages;
remote sightings are not counted as additional completed runs.

`runs/completed.json` holds exact recorded paths rounded to seven decimal places,
rotations, ground/glide flags, timer evidence, and source ticks. `runs/completed.tsv`
is the index, and `runs/sources.json` records the source census. Paths run from the
reset to the completion message; message latency leaves a few ticks past the actual
finish. No fitted timer/finish regions or solver plan are claimed yet.

`speedchecker.world.gz` comes from the 01:16:56 recording at tick 38371, bounded by
(-32, -48, -32) and (47, 63, 175). All 65 columns and 455 sections were loaded;
there are no unknown sections in those bounds. The world's server block tags are
preserved.

Regenerate from the repository root with Python 3.10+ and numpy installed:

```
python3 solver/courses/speedchecker/prepare.py
cd solver
cargo run --release -p speedchecker --bin plot_runs
```

The renderer uses `solver/crates/view` directly and draws recorded poses without
resimulating them. `runs/plots/all.png` overlays all completions by player,
`start.png` frames the start, and `001.png` through `081.png` render each completion
individually in top, side, and perspective views. Foreground blocks are cut away
around the paths. `runs/gallery.html` indexes the sheets for browsing.

## Optimization

The solver setup added on 2026-11-08 00:13:00 EST fits the timer and finish regions
from four logger sessions. Only reset-to-reset attempts with an observed timer-start
message contribute to the fit: attempts without that message cannot establish that
the player stayed inside the start area. The fit has 297 starts and 61 finishes.
The 20 foreign completions are independent checks, not boundary-fitting evidence.
All 81 extracted flight seeds reproduce their recorded positions under port and pass
`verify`. The start area's y faces are 20 and 31, and its forward face is z=3;
the finish's near face is z=147. Other faces remain conservative assumed bounds.

```
python3 solver/courses/speedchecker/prepare_solver.py
cd solver
cargo run --release -p speedchecker --bin flights
cargo run --release -p speedchecker --bin optimize
cd ..
python3 solver/courses/speedchecker/summarize.py
```

`optimize` tries each recorded deployment plus variants anchored at the recorded final
ground-to-air jump. On gliding takeoffs it searches glide-off delays of 2, 3, 4 ticks
and the recorded delay, with the earliest legal redeploy and waits of one or two more
ticks. On ordinary jumps it searches redeployment at landing+3 through landing+5:
the jump at +1 must be released at +2 before another press. Glide-off timing uses the
existing Undeploy model; immediate reactions can preserve a bounce's flight.

Each variant is solved both from its timer pose and from its deployment, with a
whole-flight DDP solve, rotation continuation, and sliding windows. The objective is
the finish-plane crossing time; candidates are ranked by their resulting timed
flight, then tracked with the faithful kernel, flown with port, and verified. The
solver constrains server-copy clearance too. A verified recording is retained when
no verified improvement is found. Times are server-tick counts times 0.05 seconds;
the recorded wall-clock hundredths can differ slightly from that tick grid.

These are **conditional flight optimizations from recorded takeoff states**. The
walking and earlier bounces from reset to that takeoff have not been optimized or
assembled into a playback plan. They are not installed in Minecraft. The result is
a best found for these seeds, not a proof of the course's optimum. In particular,
the pre-timer flight's objective is elapsed flight time; ranking uses timed duration,
but the continuous objective does not jointly optimize the timer-start phase.

Generated artifacts: `runs/optimize/NNN.json` with each result, its verified
`.traj.jsonl`, `runs/optimized.tsv`, `runs/optimization_summary.json`, and
`runs/plots/optimized_times.{png,svg}`. Takeoff velocities reconstructed from recorded
poses match all 60 matched logger snapshots within 9.4e-8 blocks/tick.

If a recording's whole solve gets stuck, `ETAS_TEMPLATE=PATH.traj.jsonl` supplies a
verified flight's timed tail as an additional warm start. It changes the optimizer's
initial guess, not the run's takeoff state. The nine initial fallbacks were retried
with the best flight (run 027) as that template. Logs are in `runs/cross_seed.log`.

## Reset-to-finish search

Added on 2026-11-08 19:05:16 EST. `full_optimize` starts at `Course::start_state()`:
exact checkpoint position, grounded and at rest, without importing any recorded
velocity or midair state. Extract its inputs separately so the old conditional-flight
results remain reproducible:

```
python3 solver/courses/speedchecker/prepare_solver.py --full-prefix --extract-only
cd solver
cargo run --release -p etas -- replay --course courses/speedchecker/course.json \
  courses/speedchecker/runs/seeds_full/*.tas > courses/speedchecker/runs/full_prefix_replay.jsonl
ETAS_TEMPLATE=courses/speedchecker/runs/optimize/027_lqmbda_7.84.traj.jsonl \
  cargo run --release -p speedchecker --bin full_optimize
```

`runs/seeds_full/` starts at the first resting pose after reset, rather than the last
rest before departure. Those tapes supply input guesses; their starting poses are
replaced by the course checkpoint. The search moves every pre-timer jump press back
1–8 ticks, individually and cumulatively from the last redeploy back to the first
jump. It also varies the walking heading and yaw/pitch in 16-tick pre-timer windows.
Each candidate is simulated from the checkpoint, with glide-offs generated 3 or 4
ticks after its actual gliding landings. Alongside uniform delays, a third scenario
uses the sequence of measured 3/4-tick delays from the recording, following landing
order rather than absolute packet times. `delay0` in a result names that scenario. Moving a press before it is legal gains
nothing: the normal movement kernel decides whether it jumps or deploys.

Equivalent states are deduplicated. A beam of 24 prefixes per recording, ranked by
raw simulated timed duration and rule failures, receives continuous flight solves
from the resulting deployment and timer-entry states. The best eight continuous
candidates within two generic ticks of the best are polished and tracked with the
faithful kernel. The final path is simulated from reset again, regenerating its
landings and glide-off arrivals, and ranked by verified server-tick duration, then
secant duration. This is a bounded local search over the whole input sequence, not
an exhaustive optimization or proof of optimality. The continuous flight objective
still minimizes elapsed flight time; timer phase is evaluated in candidate ranking.

Outputs go to `runs/full_optimize/`, separately from the conditional flight results:
per-recording `.json`, `.traj.jsonl`, and `.tas`, or `.error` when no playable result
is found. Plans carry `account=deftenvy`. Glide-offs become observed-event branches;
reactions belong to their corresponding segments. Every completed plan path must
pass playback verification. A plan can abort if the server's glide-off timing differs
from the selected scenario; this search does not establish robustness to every
packet timing or combine both delays into a shared adaptive route.

Results on 2026-11-08 19:17:34 EST: the 81-seed sweep produced three verified
reset-to-finish plans; the other 78 seed searches found no playable candidate in the
bounded search. Mixed-delay and baseline-preserving retries of runs 027, 029, 066,
072, 073, and 077 did not improve the result. Best: run 003, 139 timed ticks (6.95 s),
with timer start at tick 34 and finish at tick 173. Its first jump moves from tick 10
to tick 5. The gliding landing at tick 15 receives its glide-off at tick 19; the plan
branches on that observation and aborts on a different timing. This is a complete
checkpoint playback result; the older 6.45 s result remains a conditional midair
flight, not a complete plan.

`runs/full_optimization_summary.json` indexes successes and failed seed searches.
`full_optimize.log`, `full_mixed_retry.log`, and `full_baseline_retry.log` hold the
local search logs; `full_remote_sweep/` preserves the remote sweep outputs. Run
`python3 solver/courses/speedchecker/summarize_full.py` to regenerate the summary.

Failure diagnosis on 2026-11-08 21:32:08 EST: `clean_perfect` now saves all
counterfactual trajectories under `runs/clean_perfect/` and records post-setup
contacts, starting velocities, and maximum forward positions. `gate_clearance`
classifies the first damaging contact and queries the actual collision geometry
for a free opening at the same height. Harmless corner-alignment contacts are
excluded from the first-damage classification.

Of the 59 unsuccessful simulations, 56 first take damage at an intermediate gate
while missing its opening laterally; every one has an opening at the same height
at another x coordinate. Two first take damage at a starting side wall. One reaches
the end wall below the finish, without positive wall damage. Among the 41 failures
whose original full prefixes reproduce, the split is 39 intermediate lateral misses
and two starting side walls. The lone low-end-wall case has an uncertain baseline.
Results: `runs/perfect_bounce_failure_geometry.json` and `runs/failure_geometry.log`.

For example, run 027's counterfactual first hits the z=27 gate near
(x,y)=(4.993,9.976). Its original successful flight crosses near x=7.4; the opening
accepts that height when centered laterally in its narrow slit. Replacing lost-glide
bounces while preserving yaw therefore changes horizontal alignment enough to miss
this gate; the failure is not evidence of insufficient final height.

## Clean-suffix time optimization

Added on 2026-11-08 22:29:58 EST. `suffix_optimize` takes exactly the 78 finishers
from `runs/repair/height/`; runs 068, 071, and 078 are excluded. It preserves the
original initial state, server arrivals, and every input/state through the clean
boundary. That boundary is the latest of the ordinary setup's end, initial glide
deployment, the last wall/ceiling alignment contact, and the last setup server event
before start-area departure.
Alignment can remain gliding, so deployment alone does not identify a clean suffix.

The search starts with only the final 24 ticks unfrozen. It then moves the frozen
boundary backward in 24-tick steps, ending at the clean boundary. Each stage starts
from the previous stage's best verified run. Contact-free final-flight tails get a
DDP minimum-time solve and faithful tracking; every stage also searches yaw/pitch
changes at several scales and local input deletions to retime turns and hops.
The default budget is 2,400 exact-port trials per stage. Results rank timed ticks
first, then secant duration; this is a bounded local search, not an optimum proof.

Every trial runs the actual movement kernel. Jump is pressed on gliding grounded
ticks and released in the air, following the candidate's actual landings. Sprint
presses are suppressed when not already sprinting: otherwise a glide-off reaction
can start a sprint absent from the ideal path and change a later hop. Every accepted
improvement is independently verified, including exact reaction reproduction for
both natural glide-off delays (3 and 4 ticks). The unclean setup is never changed.

```
cd solver
ETAS_SUFFIX_MU=0 RAYON_NUM_THREADS=8 cargo run --release -p speedchecker --bin suffix_optimize
cd ..
python3 solver/courses/speedchecker/summarize_suffix.py
```

Optional positional run indices select a subset. `ETAS_SUFFIX_TRIALS` changes the
per-stage search budget. Existing better verified trajectories can seed a resumed
search only when their frozen prefix still matches. Each run gets a trajectory and
metadata in `runs/suffix_optimize/`, including every stage's frozen boundary and
before/after score. The summarizer replays all 78 with `etas verify`, checks prefix
identity, jump policy, reaction reproduction, and completion of every continuation
schedule, then writes `runs/suffix_optimization_summary.json` and
`runs/suffix_optimized.tsv`. It refuses to summarize an incomplete collection.
These simulations retain the original collection's reset/extraction uncertainties;
this search does not establish new matches to server recordings.

Timing correction added on 2026-11-08 22:33:51 EST. Some extracted prefixes contain a pose
from the previous attempt followed by a checkpoint teleport. The first raw timer
predicate can fire before that teleport (34 of the 78 source trajectories). Suffix
scoring therefore begins after the last checkpoint reset. The audit independently
replays cropped copies starting at the post-reset state and checks their timer and
finish counts against the optimizer. The saved full trajectories and frozen
prefixes retain every original row. Do not interpret the raw full-prefix verifier's
first timer as the current attempt's clock for these records.

Completed and independently audited on 2026-11-08 22:45:48 EST. All 78 runs
improved by at least one timed tick and still reach the end trigger. Best: run
061, 6.45 seconds (source pool best 6.65); median
7.625 → 6.95 seconds. Across the final continuation passes:
709 stages and 1,701,600 exact-port trials. All 153 suffix ebounces
reproduce both natural-delay reactions, every unclean prefix is identical, and
there are no damaging suffix contacts. The comparison is saved as
`runs/suffix_optimization.html`; the summary and TSV above contain the complete
collection. No new plan was installed in Minecraft.

Time-colored collection renders added on 2026-11-08 22:53:08 EST.
`runs/suffix_views/gallery.html` overlays all 78 trajectories on world renders from
`solver/crates/view`, with a shared completion-time palette, time filters, and run
isolation. It includes a whole-course top view, start top/side close-ups, and an
expandable whole-course side view. Frozen setup is dashed; rings mark the clean
boundary and small dots mark suffix ehop landings. Paths begin after the last reset,
so no line connects the previous attempt's pose to the checkpoint. The PNG exports
in the same directory include all colored paths at full resolution.

Regenerate from the repository root:

```
cargo run --release --manifest-path solver/Cargo.toml -p speedchecker --bin suffix_view
python3 solver/courses/speedchecker/make_suffix_view.py
```

Pitch-versus-position plots added on 2026-11-08 22:58:53 EST.
`python3 solver/courses/speedchecker/plot_pitch.py` writes PNG/SVG charts and a
CSV of the underlying samples in `runs/suffix_views/pitch_vs_distance.*`.
Distance is the course's forward coordinate z, and each commanded pitch is plotted
at the state before that input's tick. The charts include all 78 paths after reset,
show the frozen setup faintly dashed, retain unsmoothed inputs, and highlight run
061. Positive pitch looks down. A second panel zooms the start.

## Pitch curvature penalty

Added on 2026-11-08 23:12:24 EST. Based on elytrasim's
[quadratic curvature experiments](/Users/josie/programming_local/elytrasim/myopic-metrics/README-floor.md:227)
and [`PriceShape` / `Rough`](/Users/josie/programming_local/elytrasim/myopic-metrics/src/opt.rs:752),
new suffix searches use pitch-only `l2:2` regularization:

```
objective = timed_ticks + mu * sum((pitch[t+1] - 2*pitch[t] + pitch[t-1])^2 / 4)
mu = 0.0001 ticks per curvature unit
```

Yaw is unpenalized. The price covers only clean-suffix inputs, including seams
inside the suffix as its frozen boundary shrinks. It is part of every candidate's
objective, rather than a final smoothing pass or a time-only tie-breaker. Timed
and secant duration, pitch curvature, RMS second difference, and pitch reversals
are recorded separately. A lower priced objective may trade a timed tick for less
curvature. The numerical objective tolerance is 1e-5 ticks (0.1 raw curvature units
at the stated weight); exact ties use secant duration.

As in elytrasim's relax/project/polish work, the search tries several local-mean
projections (widths 3, 5, 9, 15), then optimizes the same priced objective using
coupled smoothing, blocks, tail shifts, and retiming. Mean projections are merely
proposals: they must still finish, verify, and reproduce perfect bounce reactions.
The time-only flight DDP is disabled in priced mode because it solves a different
objective; no first-difference yaw or pitch price is substituted for curvature.
All ordinary setup/corner alignment remains frozen, and damaging suffix contacts
are rejected.

Three pilot prices (1e-5, 1e-4, 1e-3 in tick units) were tested on run 061. The
1e-5 candidate kept 6.45 seconds and reduced pitch-curvature RMS from 31.54 to
0.88 deg/tick². At 1e-4 a different basin initially took 6.50 seconds. All pilots
can seed the chosen 1e-4 search; seeds are re-scored under that one objective.
These weights are not dimensionally interchangeable with elytrasim's price in
blocks of J.

```
cd solver
ETAS_SUFFIX_MU=0.0001 cargo run --release -p speedchecker --bin suffix_optimize
cd ..
python3 solver/courses/speedchecker/summarize_regularized.py
```

The default `ETAS_SUFFIX_MU` is now 1e-4. Set it to 0 to reproduce time-only work.
Priced results go to `runs/suffix_regularized/`; the original collection in
`runs/suffix_optimize/` is kept intact and provides each baseline. An optional
`ETAS_SUFFIX_OUTPUT` selects another output directory, and `ETAS_SUFFIX_SEEDS`
is a colon-separated list of candidate directories. The summarizer independently
replays the priced collection, checks reset-aware timing and both natural bounce
delays, recomputes curvature directly from saved pitch inputs, checks every
frozen prefix and continuation schedule, and writes
`runs/suffix_regularization_summary.json` and `runs/suffix_regularized.tsv`.

Completed and independently audited on 2026-11-09 02:44:08 EST.
All 78 finish, all frozen setup inputs/states are identical, and all 153
suffix ebounces reproduce natural-delay reactions. Total pitch-curvature cost fell
97.10%; median pitch second-difference RMS fell from
2.968 to 0.711 deg/tick². Pitch reversals
with both steps over 2 degrees fell from 219 to 13.
Best time remains 6.45 seconds; 26 runs are faster, 51 keep their tick
time, and run 053 takes one additional tick (6.75 → 6.80 seconds). Median time
remains 6.95 seconds. Run 061 keeps 6.45 seconds while its curvature RMS falls
31.536 → 0.873 and its large pitch reversals fall 14 → 0. Yaw remains unpenalized.

The final searches used 2,400 trials/stage initially and 800 trials/stage for
resumed runs, alongside coupled mean proposals. Every continuation reached its
original clean boundary. A comparator edge case that could let fractional-time
tie-breaking accumulate tiny increases in priced score was fixed and covered by
a regression test; the affected run was re-optimized. All final stage scores pass
the independent monotonicity audit. Three optimizer unit tests pass, including
explicit yaw invariance of the pitch price. These remain bounded local searches.

`python3 solver/courses/speedchecker/plot_regularized.py` writes the before/after
comparison to `runs/suffix_views/pitch_regularized_comparison.{png,svg}`.
The original time-only trajectories and their reports remain available separately.

## Inspecting optimized starts

Inspection on 2026-11-09 18:19:25 EST used the latest regularized collection,
not the earlier time-only gallery. Render it separately with:

```
cargo run --release --manifest-path solver/Cargo.toml -p speedchecker --bin suffix_view -- --regularized
python3 solver/courses/speedchecker/make_suffix_view.py --regularized
```

This writes `runs/regularized_views/`, leaving the time-only views intact.
The gallery supports run isolation and hiding frozen setup. Rings mark the
first mutable state, not timer entry.

The start variation includes different timer-exit faces: 71 runs first leave
forward, while 035, 042, 044, 045, 047, 048, and 059 leave above y=31.
Run 035 starts its timer near (4.031, 31.143, -3.991), whereas 060 starts near
(6.884, 28.032, 4.309). Their mutable starting positions differ by only 0.173
blocks and velocities by 0.01874 blocks/tick, but the results take 7.90 and
6.90 seconds. This is a useful control-transfer experiment, not proof that
those starting states have the same optimum. The frozen prefixes, angles,
and ensuing bounce sequences differ.

The final regularized stages still accepted 3–387 moves (median 42), including
50 for 061. These can be curvature-only improvements; acceptance counts do not
prove remaining time gains, but the trial budget is not a convergence test.
For future start search, distinguish bounce/contact sequences and timer-exit
faces, share control guesses across nearby states by resimulating them, and
rank reachable timer-entry states using optimized downstream flight cost.

### Aerodynamics gap experiment

Measured on 2026-11-09 18:31:00 EST with `cargo run --release --manifest-path
solver/Cargo.toml -p speedchecker --bin physics_gap`. The experiment starts each
of the 78 regularized runs at its first mutable state, replays the saved rotations
through its saved finish tick, and swaps only aerodynamics. Faithful collision,
sprint, jump delay, ground jumping, and block effects remain in use. Both saved
jump keys and a jump-on-actual-ground policy are tested. No server events occur
in these clean suffixes. The faithful control reproduces all 15,161 positions
exactly and all landing sequences. The unablated generic kernel preserves all
landing sequences; the `LiftShape::Pow(0.99)` kernel changes seven, including one
missing late landing. Six have a matched landing delayed by one tick.

With state-based jumps, smooth vanilla's pooled position error has median
0.00143 blocks, p95 12.98, and max 102.94. At the saved finish tick its median
is 0.00874, p95 52.27, and max 102.94. The 0.99 ablation has pooled median
0.1401, p95 44.55, and max 100.25; final median 0.7973, p95 80.76, and max
100.25. These are fixed-horizon errors, including subsequent path divergence:
21 vanilla and 54 ablated rollouts have damaging contacts, versus zero in the
saved suffixes. Among runs without damaging contacts, maximum final error is
0.0984 vanilla and 0.6635 ablated. All rollouts reach the measurement horizon;
that does not mean they complete the course.

`runs/physics_gap.json` includes both jump policies, quantiles, per-tick errors,
landing ticks, and damaging contacts. `python3
solver/courses/speedchecker/plot_physics_gap.py` makes the distribution chart.
This does not enable DDP or change the optimizer's objective. Its current score
uses integer timer ticks plus pitch curvature; secant duration is a tie-breaker.
The smooth kernel experiment includes generic-versus-faithful arithmetic changes;
the 0.99 comparison is not an isolated change to faithful lift alone.

## Smooth DDP through starts

Implemented on 2026-11-09 18:57:19 EST. `bounce_optimize` applies DDP to the
**entire clean suffix**, including the pre-timer bounces, seeded by the existing
78 regularized recordings. Its smooth jumping and contact dynamics live only in
`src/bounce_ddp/`; the shared generic kernel is unchanged. The old suffix searches
and their collections remain reproducible separately.

```
cargo run --release --manifest-path solver/Cargo.toml -p speedchecker --bin bounce_optimize -- 35 60 61
# Omit indices to search all 78.
python3 solver/courses/speedchecker/summarize_bounce_ddp.py
```

The objective is now **fractional timed duration + mu * pitch curvature**, in ticks,
with the same degree-based `l2:2` curvature as the regularized collection and default
`mu=1e-4`. Integer timer ticks are reported separately, not used to gate fractional
improvements. Thus an accepted result can have a lower fractional duration but a
higher integer duration because its timer/finish block-trigger phases changed.
Every saved result is re-scored using actual course rules after the last checkpoint
reset. The continuous solver uses geometric start-area exit and finish-plane entry:
pre-timer ticks are free, the exit fraction is differentiated through the selected
face, and the last tick's finish fraction is subtracted. When the timer already
started in the frozen prefix, its elapsed contribution is constant.

Continuous state is position, velocity, and the previous two pitches; controls are
absolute yaw and pitch in radians. Jump is pressed on actual grounded ticks and
released in the air. The model retains sprint and jump-delay modes, applies
vanilla small-velocity zeroing before the jump, then the ordinary 0.42F jump and
0.2 sprint impulse along the yaw, followed by unablated generic elytra dynamics.
Downward motion clips against actual start-area support faces, including the
recorded elevated y=28.5 landing. Support selection and ground/jump/timer modes
are recomputed in every line-search rollout, so landing ticks can change.

Second-order duals differentiate complete ticks, including the clipped position,
vertical-velocity reset, sprint impulse, fractional timer exit, and pitch history.
The backward pass retains full second-order dynamics; it does not assume that a
landing's position increment equals its next stored velocity. Wall and ceiling
clearance remain constraints on the L-shaped move and both server copies. Intended
floor contact has zero clearance margin. Each nearby box is constrained separately,
so a touching floor cannot conceal a nearby wall. Clearance uses quadratic penalty
continuation at 100, 1,000, 10,000, and 100,000, with DDP regularization and line
search. It is not an ablated flight solve or a faithful-forward gradient proxy.

The default budget is 40 iterations per penalty stage and two complete passes.
`ETAS_BOUNCE_ITERS`, `ETAS_BOUNCE_STAGES`, and `ETAS_BOUNCE_PASSES` change those
budgets. `ETAS_SUFFIX_MU` changes the pitch price. `ETAS_BOUNCE_OUTPUT` selects a
course-relative output directory (default `runs/bounce_ddp`). A resumed search
loads a better verified result there only if its initial state, arrivals, and frozen
prefix match the seed. Each pass starts from the best exact verified candidate.
Accepted smooth candidates are proposed to exact port throughout the solve; only
an exact objective improvement that independently verifies is retained.

Outputs are per-run `.traj.jsonl`, `.json`, and `.verify.json`, plus `summary.json`
from the auditor. The auditor independently checks exact replay, reset-aware
integer and fractional timing, curvature, objective monotonicity, frozen-prefix
identity, the state-based jump policy, absence of damaging suffix contacts, and
perfect bounce reactions for both natural delays (3 and 4 ticks). It can audit a
subset with positional indices or another output directory with `--output`.
The original regularized trajectory is retained if no verified improvement is found.

This model covers the clean gliding suffix on ordinary start-area supports. Walking,
setup wall alignment, step-ups, sneak edge backing, nonstandard block jump factors,
and lost-glide transitions are not differentiated. Original movement keys remain
on exact replay, and verification rejects any proposal those approximations break.
The recorded setup and its extraction uncertainties remain unchanged. The solver
uses bounded local searches, not a convergence certificate. No result is installed
in Minecraft or claimed as a new reset-to-finish playback plan.

Validation: `cargo test --release --manifest-path solver/Cargo.toml -p speedchecker
--lib` exercises clipped landing derivatives, ordinary and sprint jumps, jump delay,
elevated support, changing landing ticks, fractional timer faces, full tick gradients
and mixed Hessians against finite differences, wall-constraint gradients, a whole
rollout's adjoint through a bounce, and an end-to-end improving DDP solve.

First full sweep independently audited on 2026-11-09 19:01:07 EST: all 78 outputs
pass every audit. Fractional duration and priced objective improve in 72 runs;
70 runs change pre-timer inputs, and 28 change their exact landing schedules.
All 153 resulting suffix bounces reproduce both natural-delay reactions; every
frozen prefix is identical. Integer times improve in 47 runs, stay equal in 18,
and increase in 13 despite improving fractional objectives. The fresh sweep's
best integer time is 6.40 seconds and its median is 6.80 seconds, from 6.45 and
6.95 in the seed collection. `runs/bounce_ddp/summary.json` holds the complete audit;
`runs/bounce_ddp.log` holds the search log. Earlier bounded pilot/resume searches
are preserved in `runs/bounce_ddp_pilot/`; those five outputs also passed independent
audits and include a 6.30-second run 061. Different budgets/restarts need not find
the same basin, so the fresh sweep is not a convergence claim.

DDP collection renders added on 2026-11-09 20:13:37 EST:

```
cargo run --release --manifest-path solver/Cargo.toml -p speedchecker --bin suffix_view -- --ddp
python3 solver/courses/speedchecker/make_bounce_view.py
```

`runs/bounce_ddp_views/gallery.html` links the world-rendered course and start views
to a per-run time-saved chart. Paths use new fractional completion time colors.
Hover or select a path or bar to inspect both timing measures; selecting a run also
shows its regularized seed as a gray dashed overlay. The chart switches between
fractional duration and server-tick duration, with either run order or gain order.
PNG exports and projection data are saved alongside the gallery. These views use
the fresh 78-run sweep, not the separate pilot/resume collection.

Start-only perspective added on 2026-11-09 20:22:36 EST:

```
cargo run --release --manifest-path solver/Cargo.toml -p speedchecker --bin start_view
python3 solver/courses/speedchecker/make_start_view.py
```

`runs/bounce_ddp_views/start_perspective.html` shows all 78 starts in perspective,
with a maximum fractional-completion-time slider, run isolation, and a frozen-setup
toggle. Each trajectory starts at its last checkpoint reset and ends inclusively
at its first reset-aware timer-trigger tick from the audited result. Even when the
clean boundary comes after timer start, no part of the path after that timer tick
is drawn. Dots mark the endpoints. Roof and lower course geometry are cut away.
`start_perspective.png` is the static export. All 78 projected path lengths and
endpoints were checked against those tick bounds; the 6.70-second slider cutoff
shows exactly 33 runs.

Perspective revised on 2026-11-09 20:27:38 EST: camera now looks from the left
at the dense start cluster. A 12-edge wireframe shows the exact working start-area
bounds (including y=20, y=31, and z=3). All 78 runs remain available; fractional
times from the fastest run through 7 seconds receive 90% of the color ramp, and
slower runs share the final 10%. The maximum-time slider still hides slower paths.

## Installed 126-tick playback

Installed on 2026-11-09 20:35:52 EST as `speedchecker_126.tas` in the main profile's
`elytra-tas/plans/`. The previous `speedchecker.tas` independently verifies at
139 timed ticks and was renamed, byte-for-byte unchanged, to `speedchecker_139.tas`.
Both plans carry `account=deftenvy` and verify from the exact course checkpoint.

The new plan comes from pilot DDP run 061 (126 timed ticks, 6.30 seconds). Its
entire input sequence was re-simulated from checkpoint rest, without the recorded
reset teleport or imported player state. A setup-only repair adds 8 degrees of
yaw at tick 45, eliminating the small predicted wall damage at tick 49 without
changing the timed result. Explicit setup glide-offs become observed-event branches
at ticks 25 and 51 (three ticks after their actual landings). Perfect suffix bounces
have verified reaction windows. A hypothetical late reaction for the already-lost
setup bounce is omitted; its actual loss is handled by the branch.

`playback_plan` implements this checkpoint reconstruction, bounded setup repair,
branch construction, and completed-path verification. Reproduce the artifact with:

```
cargo run --release --manifest-path solver/Cargo.toml -p speedchecker --bin playback_plan -- \
  solver/courses/speedchecker/runs/bounce_ddp_pilot/061.traj.jsonl \
  solver/courses/speedchecker/runs/bounce_ddp_pilot/061.playback.tas
```

The `.playback.traj.jsonl`, `.playback.verify.jsonl`, and `.playback-build.log` files
alongside it record the reconstruction and independent plan verification. The plan
has one completed path and aborts on different setup observations. The trajectory
collections above remain unchanged; their earlier statements about not being
installed refer to those stages of work.

### Perfect setup bounce revision

Updated and installed on 2026-11-09 20:49:14 EST as `speedchecker_126.tas`.
`perfect_setup` rebuilds `061.playback.traj.jsonl` with the first setup ebounce
kept perfect: remove its explicit tick-25 glide-off, jump immediately after
the tick-22 landing, remove the recorded tick-26 redeployment jump, and add
the verified `@react 25 30 glide_off press_jump`. The actual corner landing
is now tick 51. Ticks 51–63 face into the corner (yaw 135, pitch 45), avoiding
gliding acceleration away from its walls while waiting to settle. Corner
glide-offs at ticks 53–59 (delays 2–8) have separate observed-event paths;
this landing stops in the corner rather than jumping again. All seven paths
verify from checkpoint rest with no predicted damage and 126 timed ticks.
Ticks 64–241, including their full simulated states and inputs, exactly match
the previous playback trajectory.

Reproduce with `cargo run --release --manifest-path solver/Cargo.toml -p
speedchecker --bin perfect_setup`. Outputs are
`runs/bounce_ddp_pilot/061.perfect-setup.tas`, `.traj.jsonl`, `.verify.txt`,
and `.cli-verify.txt`. Independent `etas verify` reports all seven completed
paths PASS; each bounce reaction window is checked tick by tick. This has
been installed but has not yet been tested in live playback.
