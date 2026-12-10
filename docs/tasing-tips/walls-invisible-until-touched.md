# DDP can't see a wall until it touches it (shown)

The penalty on a leg, PHR's `max(0, λ + ρ(margin − c))²`, is flat until the leg reaches the margin, so a leg just
outside it gives the backward pass no curvature. DDP steps into the wall, and the line search halves to nothing.

**What it looks like:** the same as [kinked-constraints-crawl.md](kinked-constraints-crawl.md): a plan that crawls,
with line searches that use up every halving. **How to tell them apart:** run with `ETAS_DDP_TRACE=1`, which prints the
slope of the blamed leg before the step. 0 means this mode; a blamed leg that switches nearest box means the kink.

## Evidence

Measured on academy's `f527_0.3` (the 527), re-solved by `nits solve f527_0.3 60 ...` (generic kernel, margin 0.01)
under `Clearance::EachBox`, as of 2026-12-07. Of 362 failed line searches, 352 were blamed on a leg with zero
multiplier and clearance like 0.01003. DDP's linearized dynamics predicted the step's states to 1e-7 (it knew the leg
would move 0.08 blocks into the wall). The model just priced that move at nothing.

## Fix, partial: `anticipate`

`ddp::Opts::anticipate` (commit 109ff71; `nits ... anticipate B [K]`): a band past the margin where an inactive leg
still gives the backward pass its curvature `ρ g gᵀ`. The cost is unchanged. On the 527 with `EachBox`:

| anticipate | crossing | searches that used every halving |
|---|---|---|
| 0 | 600.9375 | 466 |
| 0.005 | 600.9317 | 426 |
| 0.02 | 600.9656 | 0 |
| 0.1 | 600.9904 | 3 |

0.005 beat every push-then-release result as of 2026-12-07. A wider band stops the failed searches but lands worse: ρ
grows to 1e10 over the stages, so the borrowed curvature makes every wall in the band rigid and the steps go tiny.
Capping the borrowed curvature (`Opts::anticipate_rho`, commit 4606c42) doesn't rescue a wider band: at 0.02 blocks, a
cap of 1e3 gives 600.9427. These solves all hit the iteration cap, so their times show where a crawl stopped, not an
optimum.

## Alternative: a barrier

`Clearance::Barrier` (commit 4606c42; `nits ... clearance barrier R`) has the curvature before contact built into the
cost. As of 2026-12-07 22:30 EST it was compared against the others from six starting plans (the pushed plans of
[kinked-constraints-crawl.md](kinked-constraints-crawl.md)) at margin 0.009, so that every start is strictly clear:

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
  walls; the min solver stays smooth only because it barely moves. With the 527's price of 0.3 (`nits ... rate 0.3`),
  the three modes agree: 600.947–600.950 and roughness about 550 from three starts each. The barrier's three agree to
  0.0001.

## What it's worth

The wall handling is worth at most about 0.02 ticks, and the solver noise it removes is about 0.01. It doesn't explain
the 1–2 ticks between seeds at the 527's door, which come from which basin a solve lands in
([single-shooting-moves-everything.md](single-shooting-moves-everything.md)).
