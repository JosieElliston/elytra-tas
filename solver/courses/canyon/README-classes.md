# Obstacle-dependent route colors

Recorded **2026-11-07 18:05:50 EST**. Generate from `solver/` with:

```sh
RAYON_NUM_THREADS=6 cargo run --release -p canyon --bin routes -- classes
```

The output is `runs/classes/explorer.html`, with geometry in `classes.json` and
projected paths in `views.json`. The viewer has a branch close-up and an overview,
stage filters, per-obstacle colors, and combined active-branch regime colors.
It reads all 88 proposals, 106 saved constructed exits, and 106 verified flights
from both constructors. Only the first 60 proposals underwent construction;
saved exits are a subset of the frontiers actually tested.

## What a color means

The signature of a route records nearby obstacles and the dominant separating
face at closest approach. An obstacle farther away than the chosen relevance
distance contributes no face label. Thus routes comfortably above a post do not
get divided according to which horizontal side of it they happen to occupy.
Low routes near opposite sides get different labels. The viewer defaults to a
0.15-block relevance distance, adjustable from 0.05 to 0.5 blocks.

Per-obstacle mode colors the six outward faces and renders inactive paths gray.
Combined mode groups equal signatures over branch features at x=113..130. Colors
and IDs are assigned using all stages together, so changing the stage filter
preserves the color of an unchanged signature. Changing the distance changes the
partition. Legend entries and a selector isolate individual regimes; hovering a
path identifies its saved flight.

Features merge contiguous vertical runs of collider boxes with identical x/z
footprints. They are geometric columns, not a semantic tree/branch decomposition;
a post with several different collision footprints can still have several
features. Distance is measured over the full L-shaped movement, with the player's
0.6-block width and height. The dominant normal is a geometric proxy for the
constraint mode. Corners can change which face dominates.

The default threshold gives 18 distinct branch signatures among the 88 proposals;
69 proposals have no branch feature within 0.15 blocks. Among the 106 verified
flights, there are 58 signatures, of which 13 flights have no nearby branch
feature. These are activity signatures, not counts of topological openings or
optimization basins. A nearby collider need not influence the optimum, and a
collider can influence the route even when it ends up farther away. A stronger
relevance test would measure the change in optimized segment value after relaxing
the obstacle, or use its constraint multiplier.

Strict homotopy is not the desired partition: in three dimensions, a deformation
can slide around the end of a post or branch and connect visibly different
passages. Conversely, imposing a side label for every obstacle divides paths far
above an obstacle that does not affect them. The active-signature view makes the
intended local-regime distinction explicit without claiming a canonical global
equivalence relation.

The rendered line overlay is an x-ray view; hidden parts remain visible. It uses
the actual L moves, rather than chords between tick positions. Two tests cover
opposite sides of a low post versus clearance above it, and merging a vertical
post into one feature. All eight route-experiment tests and scoped strict Clippy
pass. This visualization does not rerun optimization or take player actions.
