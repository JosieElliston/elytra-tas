# Tasing tips

Telling a feature the optimum needs from one the optimizer left behind, and the experiments that tell them apart.
One file per tip; each says whether an experiment showed it or it is still an inference.

Most numbers here come from the same setup, which each tip repeats: academy's `f527_0.3` (the 527) re-solved from
tick 60 to the finish with the generic kernel at margin 0.01, by `nits`
(`solver/courses/academy/src/bin/nits.rs`, usage in its module doc), as of 2026-12-07. Its outputs go to
`runs/nits/`, which is gitignored, so the plans behind the numbers may be gone.

## Tips

- [Reading a plot](reading-a-plot.md): before judging any change to a plan, or reading a wall contact as binding.
- [The solver crawls at kinked constraints](kinked-constraints-crawl.md): a "converged" plan with small reversals at
  wall contacts, or a test that reads "no change".
- [DDP can't see a wall until it touches it](walls-invisible-until-touched.md): line searches failing on legs just
  outside the margin; choosing `anticipate` or `Clearance::Barrier`.
- [Any change to the controls moves everything after it](single-shooting-moves-everything.md): before perturbing a
  seed to explore nearby lines.
- [A pinned smoothing solve doesn't smooth](pinned-smoothing-doesnt-smooth.md): before trusting `nits ... pin` or
  `ideas calm` to say no smoother path exists.
- [Seams from how the plan was built](partition-seams.md): a one-tick snap at a tick tied to a window or a join,
  not to the world.
- [A polished suffix can pin a better segment](corner-lock-in.md): a seam that lands only at small shifts, or
  clips a wall while reaching its target state almost exactly.
- [Features that look wrong but are wanted](wanted-features.md): before "fixing" the 527's door bob, lamp yaw jump,
  room look-up or pitch drops from 90°.
- [Controls that barely matter](controls-that-barely-matter.md): a feature that costs almost nothing to ban, and
  that DDP leaves where the seed put it.

## Not yet tested

- **Other ways into a stretch** (the 527's lamp, and the room at 5 137 23): these need lines in another route class,
  and the local solver won't find them ([single-shooting-moves-everything.md](single-shooting-moves-everything.md)).
  They need a route search.
- **How the L-step's phase shapes these choices**: the 527's contacts pass corners by moving y first and then
  horizontally. Moving a line half a tick changes which legs touch which corners, so compare nearby lines only after
  re-solving each, never by shifting time alone.
