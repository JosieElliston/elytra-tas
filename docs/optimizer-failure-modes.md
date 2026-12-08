# Optimizer failure modes

How to tell a feature the optimum needs from one the optimizer left behind, what each kind looks like in pitch and
yaw against time, and the experiment that tells them apart. Each entry says whether an experiment showed it or it
is still an inference.

Measured on academy's `f527_0.3` (the 527), re-solved from tick 60 to the finish with the generic kernel at margin
0.01, as of 2026-12-07 19:30 EST. Ticks are the 527's own (`runs/relax`, 48 less than the slabland plan's).
The experiments are `nits` (`solver/courses/academy/src/bin/nits.rs`, usage in its module doc); its outputs are under
`runs/nits/`, which is gitignored.

## Reading a plot

Plot pitch, Δpitch and Δyaw per tick, and mark the ticks where the walls carry a multiplier (`nits` writes `mult` per
tick; `ideas prices` sums them per stretch). A contact at exactly the margin with no multiplier is touching, not
pushing: removing that wall changes nothing.

Never judge a change against the base plan's time. Judge it against a control re-solved the same way
(`nits solve BASE T0 ctl`), because a re-solve moves the time on its own.

## 1. The solver crawls at kinked constraints (shown)

What it looks like: small reversals in pitch or yaw, under about 10°, on ticks with a multiplier, that come out
different in each re-solve. An example is the last turn, t563–566. A "converged" plan that any small push improves.

Evidence:
- The control solve uses all 300 iterations in each of seven stages, and the time stays at 540.9454.
- With `ETAS_DDP_TRACE=1`, 656 of 1662 iterations use up all 12 line-search halvings. Most accepted steps are
  about 1/1000 of the step DDP proposes. The model expects about 1e-3 ticks of gain from a full step.
- Yet pushing the plan and then solving again lands about 0.008 ticks better: rotation priced at 0.1 gives
  600.9391, a pitch floor of -1.5° at the room gives 600.9377, and dropping the server walls then putting them back
  gives 600.9361, all against the control's 600.9454.

Cause: a leg's clearance is a minimum over boxes. Where two boxes are about equally near, its gradient jumps from
one to the other. The trace blames each failed line search on the legs whose wall cost a small step raised most:
- The server's tick-behind copy (`Opts::server`) accounts for 834 of 1485 blames, and 392 of those switch nearest
  box. The worst single tick is t380, at the seam between two of the boxes of a hopper at (-12.5, 52, -95.4).
- The server's own copy accounts for 391, and the move's legs for 260.
- None of the blamed steps flip the L-step's axis order.

Consequence: a test that needs the solver to move can read "no change" because the solver can't move. Removing a
contacted block (`allow`) gave 600.9454 to four decimals at every spot tried. Treat "no change" as no evidence.

Fix, partial: `Opts::clearance` (`ddp::Clearance`), as of 2026-12-07 21:30 EST.
- **`EachBox`** makes each box near a leg its own constraint with its own multiplier, so there's no min to kink.
  It's exact. From the 527's own seed it reaches 600.9375 with no push, against 600.9454. It cuts the searches that
  use up every halving from 624 to 466, and takes 13 s against 9 s.
- **`Soft(T)`**, a soft-min over the boxes near a leg, never reads over the true clearance. So it costs time
  until T is scheduled down: +0.06 ticks at T 0.01, and at T 0.001 it is no better than the min. T can't be large:
  with every box near the margin, a soft-min reads up to `T ln n` under the nearest, which the margin must absorb.

## 1b. DDP can't see a wall until it touches it (shown)

The penalty on a leg, PHR's `max(0, λ + ρ(margin − c))²`, is flat until the leg reaches the margin, so a leg just
outside it gives the backward pass no curvature. Under `EachBox`, 352 of 362 failed line searches were blamed on
such a leg, with zero multiplier and clearance like 0.01003. DDP's linearized dynamics predicted the step's states
to 1e-7 (it knew the leg would move 0.08 blocks into the wall). The model just priced that move at nothing.

What it looks like: the same as 1. The trace (`ETAS_DDP_TRACE=1`) prints the slope of the blamed leg before the
step; 0 means this mode.

Partial fix: `Opts::anticipate`, a band past the margin where an inactive leg still gives the backward pass its
curvature `ρ g gᵀ`. The cost is unchanged. On the 527 with `EachBox`:

| anticipate | crossing | searches that used every halving |
|---|---|---|
| 0 | 600.9375 | 466 |
| 0.005 | 600.9317 | 426 |
| 0.02 | 600.9656 | 0 |
| 0.1 | 600.9904 | 3 |

0.005 beats every push-then-release result so far. A wider band stops the failed searches but lands worse: ρ grows
to 1e10 over the stages, so the borrowed curvature makes every wall in the band rigid and the steps go tiny.
Capping the borrowed curvature (`anticipate_rho`) doesn't rescue a wider band: at 0.02 blocks, a cap of 1e3 gives
600.9427. These solves still all hit the iteration cap, so their times show where a crawl stopped, not an optimum.

A barrier, `Clearance::Barrier`, has the curvature before contact built into the cost. As of 2026-12-07 22:30 EST,
it was compared against the others from six starting plans (the pushed plans of section 1) at margin 0.009, so
that every start is strictly clear:

| Mode | Best | Spread over starts | Roughness (sum, ticks ≥ 2) | Iterations |
|---|---|---|---|---|
| min | 600.9311 | 0.017 | 676, 48 | 1490 |
| each box + anticipate 0.005 | 600.9237 | 0.015 | 1443, 82 | 1516 |
| barrier, reach 0.01 | 600.9195 | 0.007 (4 of 6 starts) | 1555, 86 | 832 |

- **The barrier is fragile.** It finds the most and lands most consistently, but it needs a start strictly clear of
  the margin: the no-server start begins inside a server wall and never moves. At reach 0.03 or 0.1 it fails nearly
  every line search, for a reason not yet found.

- **Faster plans here are rougher, and that's the missing price, not the mode.** The 527 was finished with rotation
  priced at 0.3 (`ideas finish ... 0.3`). Unpriced, every solver that can move away from it turns sharper at the
  walls. The min solver stays smooth only because it barely moves. With the 527's price of 0.3, the three modes
  agree: 600.947–600.950 and roughness about 550 from three starts each. The barrier's three agree to 0.0001.

So the wall handling is worth at most about 0.02 ticks, and the solver noise it removes is about 0.01. It doesn't
explain the 1–2 ticks between seeds at the door, which come from which basin a solve lands in.

## 2. Any change to the controls moves everything after it (shown)

The solve is single-shooting: it flies the controls open loop, so a change early in the run moves every later
tick. Every one of 24 smooth waves of ±3° on the seed came back infeasible from a whole-run solve, and so did ±10°.
At the last turn, 1/64 of a proposed step moves a leg from 0.011 clearance to -0.36.

Consequence: a seed can't be perturbed to explore nearby lines. Variety has to come from the states (a line moved
in space, then re-flown), from walls added with `forbid`, or from pushes like a floor or a rotation price.

## 3. A pinned smoothing solve doesn't smooth (shown)

`nits ... pin T1 W` re-solves a stretch to the base's own state at T1, on time, with rotation priced. The solved
plan was identical at every weight from 0.3 to 1e5, at the door, window, lamp, room, middle and last turn. The
reason: a `Goal::Reach` solve counts as done once it is feasible, and the first stage only repairs the seed's
0.0099 clearance. "No smoother path to that state" from this test means nothing. `ideas calm` holds 0.012 against
plans built at 0.01, which confounds it too.

## 4. Seams from how the plan was built (shown, 2026-11-05 to 11-06)

What it looks like: a kink in the rate, often a one-tick snap, at a tick tied to the solver's partition rather
than to the world:
- a `Goal::Reach`'s last ticks, where it pays its end-state error;
- the tracker's window ends, every 24 ticks;
- the ends of smoothing windows;
- the join between a prefix and a flight. The snap at -34.4 193.5 151.5 was a join landing on pitch 0.0004.

Fixed by whole-run passes and a tracker that re-solves every tick (`ideas finish`). Any new windowed stage brings
the seams back.

## 5. Features that look wrong but are wanted (shown)

These appear in every variant: the control, rotation priced and then released, server walls dropped, and a floor
somewhere else. Removing them costs time, or the solve can't do without them.

- **The door's bob, t66–131**: pitch goes 38, 18, 41, 12, 20, 13, 18 degrees. Pricing rotation shrinks it a little
  and costs 0.004 ticks after release. That it's energy management (diving, then turning the fall into speed) is an
  inference.
- **The yaw jump at the lamp, t87–90**: yaw rate goes from -0.7 to +1.3 °/tick in two ticks, on the lamp post's
  contact, which carries a multiplier. That's how a path pressed on a corner looks. Whether a different line before
  it avoids the corner is a route question and untested.
- **Looking up as the room exits, t203–211, about -2°**: a floor at -1.5° works, and comes out faster (see 1), but
  -1° goes infeasible even when the floor is tightened in steps. The yaw reversal at t225 lies on the contacts with
  the spruce log at (12, 134, 9) and the stone bricks at (13, 134, 6).
- **Pitch dropping from 90° in one or two ticks**, at t191, t333, t403, t539 and t573, each on or next to a contact.
  The plans you flagged earlier polished back to these from several seeds.

## 6. Controls that barely matter (shown)

The look-up at t368–374 (about -2°) costs 0.001 ticks to ban. It isn't harmful, it just doesn't matter. Banning it
makes the yaw kink at the hopper contact at t380 bigger, so the two trade against each other. Yaw at pitch near 90°
is the same kind: on the 527 it turns 138° in one tick at t177.

## Not yet tested

- **Other ways into a stretch** (the lamp, and the room at 5 137 23): these need lines in another route class, and
  item 2 says the local solver won't find them. They need a route search.
- **How the L-step's phase shapes these choices**: the contacts here pass corners by moving y first and then
  horizontally. Moving a line half a tick changes which legs touch which corners, so nearby lines can be compared
  only after each is re-solved, never by shifting time alone.
