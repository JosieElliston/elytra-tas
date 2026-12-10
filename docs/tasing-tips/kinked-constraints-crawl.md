# The solver crawls at kinked constraints (shown)

**What it looks like:** small reversals in pitch or yaw, under about 10°, on ticks with a wall multiplier, that come
out different in each re-solve. A "converged" plan that any small push improves. On the 527, the last turn,
t563–566, is an example.

**Consequence:** a test that needs the solver to move can read "no change" because the solver can't move. Removing a
contacted block (`nits ... allow`) gave 600.9454 to four decimals at every spot tried. Treat "no change" from the
default clearance as no evidence.

## Evidence

Measured on academy's `f527_0.3` (the 527), re-solved by `nits solve f527_0.3 60 ...` (generic kernel, margin 0.01,
default `Clearance::Min`), as of 2026-12-07 19:30 EST. Ticks are the 527's own (`runs/relax`, 48 less than the
slabland plan's). The control crosses at 600.9454.

- The control solve uses all 300 iterations in each of seven stages, and the time stays at 600.9454.
- With `ETAS_DDP_TRACE=1`, 656 of 1662 iterations use up all 12 line-search halvings. Most accepted steps are about
  1/1000 of the step DDP proposes. The model expects about 1e-3 ticks of gain from a full step.
- Yet pushing the plan and then solving again lands about 0.008 ticks better: rotation priced at 0.1 (`rate 0.1`)
  gives 600.9391, a pitch floor of -1.5° at the room gives 600.9377, and dropping the server walls (`noserver`) then
  putting them back (`seed`) gives 600.9361.

## Cause

A leg's clearance is a minimum over boxes. Where two boxes are about equally near, its gradient jumps from one to the
other, and DDP's model holds only for a tiny step. The trace blames each failed line search on the legs whose wall
cost a small step raised most:

- The server's tick-behind copy (`ddp::Opts::server`) accounts for 834 of 1485 blames, and 392 of those switch nearest
  box. The worst single tick is t380, at the seam between two of the boxes of a hopper at (-12.5, 52, -95.4).
- The server's own copy accounts for 391, and the move's legs for 260.
- None of the blamed steps flip the L-step's axis order.

## Fix, partial

`ddp::Opts::clearance` (`ddp::Clearance`, commit a947a5f; `nits ... clearance each R` or `clearance soft T`):

- **`EachBox`** makes each box near a leg its own constraint with its own multiplier, so there's no min to kink. It's
  exact. From the 527's own seed it reaches 600.9375 with no push, against 600.9454. It cuts the searches that use up
  every halving from 624 to 466, and takes 13 s against 9 s.
- **`Soft(T)`**, a soft-min over the boxes near a leg, never reads over the true clearance, so it costs time until T
  is scheduled down: +0.06 ticks at T 0.01, and at T 0.001 it is no better than the min. T can't be large: with every
  box near the margin, a soft-min reads up to `T ln n` under the nearest, which the margin must absorb.

`EachBox` still fails most of its remaining line searches for a different reason:
[walls-invisible-until-touched.md](walls-invisible-until-touched.md).
