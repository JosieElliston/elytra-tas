# Any change to the controls moves everything after it (shown)

The DDP solve is single-shooting: it flies the controls open loop, so a change early in the run moves every later
tick. Near walls that makes a perturbed seed infeasible almost always.

**Consequence:** a seed can't be perturbed to explore nearby lines, and a local solve won't move a flight from one
basin (route class) to another. Variety has to come from the states (a line moved in space, then re-flown), from
walls added with `nits ... forbid`, from pushes like a pitch floor or a rotation price, or from a route search over
the dynamics (`etas::search`).

## Evidence

On academy's `f527_0.3` (the 527), re-solved from tick 60 to the finish by `nits` (generic kernel, margin 0.01), as of
2026-12-07:

- Every one of 24 smooth waves of ±3° on the seed (`nits ... noise`) came back infeasible from a whole-run solve, and
  so did ±10°.
- At the last turn, 1/64 of a proposed step moves a leg from 0.011 clearance to -0.36.
