# elytra-tas

this is a collection of elytra tas tools, specifically for the [EMC](https://elytramc.net) server. we have a 527 tick tas for [academy](https://www.youtube.com/watch?v=WmnTRuaHL50).

## solver

[`solver/`](solver/README.md) is the core toolkit. it contains the framework, including an optimized flight kernel and the `etas` cli, and the work on individual courses.

## mod

a open-loop playback has an exponentially small chance of working due to network nondeterminism (how bad this is depends on the [phase](docs/tick-phase.md) between the client and server). this occurs when [ebouncing](docs/ebounces.md) or when taking damage or when inside a [booster](docs/emc-course-rules.md). rather than an open-loop playback, we have plans that choose between open-loop segments based on what we observe to have happened.

the mod handles playback, and logs more than flashback, and allows for changing the phase.

## emc timer

the emc timer is (server-side) realtime, rounded to 0.02s.
so, with negligible lag, a 20 tick run is 1.00, a 22 tick run is 1.10,
but a 21 tick gives 1.04 or 1.06 at random.
we also see times like 1.02 or 1.08,
which means there was >10ms of error.
these should generally be considered as actually being 20 / 22 ticks,
but it's also possible that there was >20ms of error and it was actually 21 ticks.

you might think that the timer starts once you exit the start region and ends once you enter the end region. actually, the rule is that the previous tick must be outside the start region, and that the previous tick must have been inside a different block.
