# A pinned smoothing solve doesn't smooth (shown)

`nits ... pin T1 W` re-solves a stretch to the base's own state at T1, on time, with rotation priced at W, to ask
whether a smoother way there exists at no cost in time. It can't answer that: a `Goal::Reach` solve counts as done
once it is feasible, and its first stage only repairs the seed's clearance, so it stops before the rotation price
does anything. "No smoother path to that state" from this test means nothing.

## Evidence

On academy's `f527_0.3` (the 527), from tick 60, margin 0.01, as of 2026-12-07: the solved plan was identical at
every weight from 0.3 to 1e5, at the door, window, lamp, room, middle and last turn. The seed's clearance there was
0.0099, just under the margin.

`ideas calm`, the same kind of pinned re-fly with rotation priced, is confounded differently: it holds 0.012 against
plans built at 0.01, so it can't tell a smoother path from a looser one.
