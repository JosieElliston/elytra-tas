# Features that look wrong but are wanted (shown)

Features of academy's `f527_0.3` (the 527) that look like optimizer leftovers but aren't. They appear in every
variant tried: the control, rotation priced and then released, server walls dropped, and a pitch floor somewhere
else. Removing them costs time, or the solve can't do without them. Re-solved from tick 60 by `nits` (generic
kernel, margin 0.01), as of 2026-12-07; ticks are the 527's own.

**How to recognize one in another plan:** it sits on or next to a wall contact that carries a multiplier
([reading-a-plot.md](reading-a-plot.md)), and polishing from other seeds comes back to it. Test it with a push that
forbids it (`nits ... floor`, `forbid`, `rate`), judged against a control, and keep in mind that "no change" from the
default clearance proves nothing ([kinked-constraints-crawl.md](kinked-constraints-crawl.md)).

- **The door's bob, t66–131**: pitch goes 38, 18, 41, 12, 20, 13, 18 degrees. Pricing rotation shrinks it a little
  and costs 0.004 ticks after release. That it's energy management (diving, then turning the fall into speed) is an
  inference.
- **The yaw jump at the lamp, t87–90**: yaw rate goes from -0.7 to +1.3 °/tick in two ticks, on the lamp post's
  contact, which carries a multiplier. That's how a path pressed on a corner looks. Whether a different line before
  it avoids the corner is a route question and untested.
- **Looking up as the room exits, t203–211, about -2°**: a floor at -1.5° works, and comes out faster (because it
  pushes the solver off a crawl, [kinked-constraints-crawl.md](kinked-constraints-crawl.md)), but -1° goes infeasible
  even when the floor is tightened in steps. The yaw reversal at t225 lies on the contacts with the spruce log at
  (12, 134, 9) and the stone bricks at (13, 134, 6).
- **Pitch dropping from 90° in one or two ticks**, at t191, t333, t403, t539 and t573, each on or next to a contact.
  Plans polished from several other seeds came back to these.
