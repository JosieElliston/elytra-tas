# Seams from how the plan was built (shown, 2026-11-05 to 11-06)

**What it looks like:** a kink in the rotation rate, often a one-tick snap, at a tick tied to the solver's partition
of the run rather than to the world. Check whether the tick is one of these:

- a `Goal::Reach`'s last ticks, where it pays its end-state error;
- a tracker window's end: `refly::track` re-solves every `window` ticks (academy's `tas` and `anneal` try 24, 12, 6
  and 3, as of 2026-12-10);
- the ends of smoothing windows (`smooth::WINDOWS`);
- the join between a prefix and a flight. On academy, the snap at -34.4 193.5 151.5 was a join landing on pitch
  0.0004.

**How to tell it from a wanted feature:** a wanted feature sits on a wall contact with a multiplier and survives
re-solves from other seeds ([wanted-features.md](wanted-features.md)); a seam moves when the windows or the join move.

**Fix:** a whole-run pass with no windows: `ideas finish` solves from one tick to the finish as one solve and flies it
under the faithful kernel with `refly::follow`, which re-solves every tick and flies only that tick. Any new windowed
stage brings the seams back.
