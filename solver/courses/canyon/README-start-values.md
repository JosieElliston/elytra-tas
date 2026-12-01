# Crossing values and startup repair

Implementation notes recorded 2026-11-08 04:14:16 UTC.

The experiment estimates a crossing's value by finding a complete continuation and
optimizing that flight over the whole map, with the crossing state fixed. Startup
reconstruction is not a prerequisite for valuing an observed crossing. Startup
repair is a separate source of additional crossing samples.

## Observed crossings

`prepare_starts.py` reads both completed and incomplete runs from the existing
partition. It retains the start selector's local, contiguous, airborne-gliding
eligibility checks, but exports every eligible crossing instead of four cluster
representatives. The current census supplies 275 crossings: 115 completed and 160
incomplete. Two subsequent recorded poses and their rotations accompany each
sample; valuation checks their reproduction before using an observed snapshot.
The inherited velocity filters still restrict this census's support.

`observed.json` contains these samples. `samples.json` additionally includes any
repair directories supplied with `--augment`. No interpolation or state jitter is
used. The saved observed timer offset is provenance; each new flight's actual
timer-start predicate is evaluated again, because changing the controls can change
the first qualifying move.

With `--extract COUNT`, the script also extracts startup input tapes, interleaving
completed and incomplete attempts. Extraction warnings are recorded, not treated
as proof that a tape reproduces. `starts` refits keys against the world and refuses
a tape whose simulated startup differs from the recording by more than 0.002
blocks. Failure to reconstruct a startup does not invalidate its observed crossing.

## Rotation-only startup repair

`starts` operates through actual collisions with the movement port. Its controls
are absolute yaw and pitch. A numerical iLQR backward pass uses position and
velocity, linearizing around the nominal trajectory's discrete state. Each forward
line-search trial carries the full player state and recomputes contacts and event
timings. This is a local hybrid optimization heuristic, not a differentiable
airborne approximation of a bounce or a guarantee of crossing timing boundaries.

A bounce's jump, server glide-off, and redeployment are timed relative to its
actual landing. Jump delay is ramped down one tick at a time to one; lost-glide
duration is then ramped down to zero, one bounce at a time. Zero removes that
bounce's server glide-off. An accepted stage initializes the next; a rejected
stage stops the ramp, retaining earlier accepted samples. Landing ticks can move.

Guidance is deliberately soft:

- Landing position error divided by two blocks.
- Incoming **unit** velocity error multiplied by two. Speed is not targeted.
- Weak distance to the original flight leg's continuous line segments, divided by
  eight blocks. Using recorded points instead would indirectly favor the original
  timing and speed.
- An eight-block exit neighborhood, with no target crossing velocity or direction.

Horizontal collisions are penalized, and accepted repaired flights must be free
of them. They must retain the intended number of landings, reach an airborne
gliding crossing with positive forward speed, and have exactly the requested
number of non-gliding ticks. Each saved stage replays exactly through the port and
is independently checked against the faithful kernel's full state, tick by tick.

Deliberate corner alignment is preserved: four stationary moves identify a settled
setup, and repair begins at the first clean deployed state after the last such
setup. Ground-flag toggles without a real departure are one contact episode. This
keeps the intentional corner setup from being interpreted as a delayed ebounce.
The preserved input prefix and its earlier network events remain in the artifact;
only bounces after the chosen launch are repaired. This is conditional on that
recorded launch state, not a newly verified playable startup from the reset.

Repair outputs are `method.json`, `summary.json`, `stage_NNN.traj.jsonl`, and
`augmented.json`. The latter contains accepted crossing states and their full
player states. It includes the baseline for calibration. Existing outputs are
cleared from the manifests before a rerun so a failed rerun cannot publish stale
accepted samples.

## Finding and optimizing continuations

`routes start-values COUNT` uses the verified full-map flight bank. It selects
donors from each existing entry state, then adds early-route alternatives, up to
six donors. It tries direct control reuse at every measured finish face, then
position-and-velocity bridges at x=-240 and x=-150 over several horizons. A copied
suffix is always rolled out from the actual bridge state and checked.

If these do not complete, it tries whole-route repair from the changed initial
state, then feedback tracking of a donor. Tracking solves short reaches with
endpoint velocity free and executes only the first half before replanning.
These continuations are proposal mechanisms, not value estimates.

Up to two complete seeds per crossing receive unrestricted sliding-window and
whole-course time optimization. The crossing remains fixed; bridge targets and
temporary tracking pins are gone. Finish-face solves try the measured staircase
boxes. Direct reuse also accepts these faces: requiring x=495 first would discard
known fast flights that finish earlier. Every result receives faithful tracking
and port/course verification.

The reported value is the minimum **verified** timer found, an upper bound on the
best attainable time. `best_finish_ticks` separately records remaining duration
from the sampled crossing. Failed continuations remain `unresolved`, and snapshots
that fail the adjacent-pose check are `invalid_snapshot`. Neither receives an
invented slow value. Trial results and continuation attempts remain available per
sample; this finite local search can miss better routes.

## Commands

Run these from the repository root:

```sh
python3 solver/courses/canyon/prepare_starts.py --extract 12

cargo run --release --manifest-path solver/Cargo.toml -p canyon --bin starts -- \
  solver/courses/canyon/runs/start-values/startup_001.tas \
  solver/courses/canyon/runs/start-repair-incomplete 100

python3 solver/courses/canyon/prepare_starts.py \
  --augment solver/courses/canyon/runs/start-repair-incomplete

START_VALUES_INPUT=solver/courses/canyon/runs/start-values/samples.json \
RAYON_NUM_THREADS=6 cargo run --release --manifest-path solver/Cargo.toml \
  -p canyon --bin routes -- start-values 12
```

For the repaired 16.38 startup, use
`runs/fullmap-entry/finish_polished.traj.jsonl` as `starts`' input. Its preserved
corner setup ends before the clean launch at tick 89; the three subsequent
landings are at recorded ticks 97, 108, and 119.

`START_VALUES_OFFSET` selects the first sample, `START_VALUES_ROUNDS` defaults to
three, and `START_VALUES_OUTPUT` selects a directory beneath Canyon's `runs/`.
Each sample has its own directory; summaries and method files include the offset
so disjoint batches can share an output directory. These commands do not operate
Minecraft or modify player state.

## Validation

```sh
cargo test --manifest-path solver/Cargo.toml -p canyon --bin starts --bin routes
cargo clippy --manifest-path solver/Cargo.toml -p canyon \
  --bin starts --bin routes --no-deps -- -D warnings
```

The startup tests check exact perfect-bounce replay, contact-relative glide loss
when rotations change the landing tick, invariance of the terminal guide to speed
magnitude, continuous spatial projection between recorded poses, delayed ground
jumps, and safe rejection of an unexpected landing with no reference bounce.

## Pilot results

Results recorded 2026-11-08 04:19:13 UTC.

Three startup families were repaired successfully: the recorded 16.38 entry, a
completed sonicpineapple attempt with timer message at replay tick 2578, and an
incomplete sonicpineapple attempt at tick 8379. Each had two one-tick glide losses
after the chosen launch. All nine baseline/intermediate/perfect stages reproduced
exactly through both kernels, retained their intended landings, and had no
horizontal contacts. Three additional checked startups were already perfect after
their setup; these contribute three baseline snapshots. The combined manifest has
275 observed samples plus 12 accepted repair snapshots, including baselines.

The 16.38 family's deliberate corner setup is preserved through its launch at
tick 89. The two additional families have no detected settled corner; optimization
starts at their first clean deploy, tick 8. Startup input reconstruction was tried
on 12 interleaved completed/incomplete attempts; five had no extraction fit
problems and all five passed startup reproduction. A separate attempt with fit
problems was rejected for a 0.768476-block mismatch. Its observed crossing remains
eligible for independent valuation.

Full-map valuation evaluated 13 samples: four observed crossings and nine repair
stages. Every sample obtained a verified continuation. Of 120 final flight trials,
116 passed course verification; rejected trials do not enter the value labels.

| Startup family | Original | First loss removed | Both losses removed |
| --- | ---: | ---: | ---: |
| Recorded 16.38 entry | 325 ticks | 327 ticks | 325 ticks |
| Completed sonicpineapple @2578 | 328 ticks | 328 ticks | 328 ticks |
| Incomplete sonicpineapple @8379 | 326 ticks | 327 ticks | 327 ticks |

The four other observed crossings obtained 327, 326, 326, and 328 ticks. The
unchanged 16.38 crossing recovers its existing 325-tick incumbent, which checks
the finish-face handling. Some starts joined a donor from a different original
entry; exact joins were useful once donors from all four entries were considered.

These are finite-search upper bounds, not a measured ordering of intrinsic start
quality. In particular, the partial repair can lose access to a fast donor's local
basin even for a small state change. This pilot demonstrates successful physical
repairs and continuation construction; it has not demonstrated a faster start.
The geometric fit often compensates for the removed glide loss with rotations,
so a perfected startup need not produce a much faster crossing under this fitting
objective. Only 13 samples were valued, not the complete 287-sample manifest.

Artifacts are under `runs/start-values/`: `audit.json` collects all 13 value labels;
`experiment/` holds the first seven and `augmentation-values/` holds the six new
stages from the completed/incomplete pair. `repair-audit.json` records the broader
startup checks, and `repairs/` holds their trajectories. The repaired 16.38 family
is in `runs/start-repair-spatial/`. Earlier `pilot-*` and `start-repair-*` directories
retain exploratory runs; they are not the final result set.

## Exit-state visualization

Added 2026-11-08 04:38:23 UTC. Rebuild from the repository root:

```sh
cargo run --release --manifest-path solver/Cargo.toml -p canyon --bin start_value_scene
python3 solver/courses/canyon/plot_start_values.py
```

`runs/start-values/visualization/exit-values.html` contains a rotatable 3D plot,
front-face projection, and last-hop-span/time scatter. Click a state or use the
valued-state picker to inspect its last hop. Segments show exit velocity multiplied
by the selected number of ticks; they are direction/speed glyphs, not simulated
future trajectories. Room collision geometry comes from the world file; the
reference image is rendered with the `view` crate.

The plot combines the current census, accepted repair snapshots, pilot labels,
and best verified times at the four entry states in the full-map bank. Only
recording-round-off duplicates are combined (position below 2e-6 blocks, velocity
below 5e-7 blocks/tick); there is no neighborhood value interpolation. The current
plot has 282 states, 16 with optimized value labels. Unvalued states are gray.

Boundary locations follow the actual axis-ordered movement legs from the position
before the exit tick. Colors label the associated tick-end states, rather than
claiming a continuously simulated state on the plane. Of the 275 recorded exits,
126 leave through the front and 149 through the bottom; the 3D plot retains both.
The front-face subplot includes only actual front exits. Last-hop span is the
horizontal distance from the final grounded pose to the exit tick-end position;
the selected-state detail also reports takeoff height and airborne ticks.
