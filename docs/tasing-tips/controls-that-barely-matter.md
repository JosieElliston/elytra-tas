# Controls that barely matter (shown)

Some features cost almost nothing to ban: they aren't harmful, they just don't matter, so DDP moves them only a
little and they stay wherever the seed put them. A polished plan keeps its seed's shape there (a beam's steps in
pitch, for example).

**How to recognize one:** banning it (`nits ... floor`) changes the crossing by about 0.001 ticks, against a control
([reading-a-plot.md](reading-a-plot.md)). Banning one can enlarge another nearby, so they trade against each other.

## Evidence

On academy's `f527_0.3` (the 527), re-solved from tick 60 by `nits` (generic kernel, margin 0.01), as of 2026-12-07:

- The look-up at t368–374 (about -2°) costs 0.001 ticks to ban. Banning it makes the yaw kink at the hopper contact
  at t380 bigger.
- Yaw at pitch near 90° is the same kind: there yaw hardly affects the flight, and the 527 turns 138° in one tick at
  t177.
