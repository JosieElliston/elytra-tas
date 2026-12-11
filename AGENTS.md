# AGENTS

this folder is for the elytra tas project.
we'll be tasing on the elytramc.net / emc server.
on emc, we'll be tasing on my alt `deftenvy`, *not* my main `lqmbda`.
i have admin approval for doing this; my alt was given a competitive ban so that i can tas with it.

the initial work was done with [minescript](/Users/josie/Library/Application Support/ModrinthApp/profiles/main/minescript), now mostly superseded by the mod (`mod/`, `/etas play`).
any script that modifies player state should assert that the active account is my alt, except in singleplayer.
scripts that don't take player actions, like the replay grabber, are fine to run on my main.

you can use `ssh cif-cluster` for compute.

to look at a map or run in its context, use the `etas view` command or the `solver/crates/view` library.

## mod

install the mod with

```
cd mod && ./gradlew build
cp build/libs/elytra-tas-VERSION.jar "$HOME/Library/Application Support/ModrinthApp/profiles/main/mods/"
```

and rename the previous version's jar in `mods/` to `.disabled`

plans go in `<profile>/elytra-tas/plans/`

## Docs

How the game and server behave:

- [docs/emc-course-rules.md](docs/emc-course-rules.md): EMC course rules, as measured:
  boosters, wall-hit echoes, the timer, region faces, start areas
- [docs/ebounces.md](docs/ebounces.md): when a bounce keeps the glide, and how often
- [docs/tick-phase.md](docs/tick-phase.md): `/etas phase`, its intervals, and how client wait
  and server wait affect bounces
- [docs/things-that-bite.md](docs/things-that-bite.md): vines on EMC, Flashback's yaw, tick
  order, packet IDs, sprint window

Using the tools:

- [docs/playback.md](docs/playback.md): `/etas play` and `/etas queue`: options, branching,
  refusals, when inputs land
- [docs/grab.md](docs/grab.md): `/etas grab`, which watches leaderboard replays while Flashback
  records, and `tools/grabs.py`, which checks the viewings
- [docs/logger.md](docs/logger.md): the network/tick logger: what it records, what its times
  mean, checking mixins without a client
- [tools/README.md](tools/README.md): the Python tools: reading replays and logs, extracting
  tapes and worlds, fitting courses
- [minescript/README.md](minescript/README.md): the older in-game scripts, mostly superseded
  by the mod
- [docs/tasing-tips/](docs/tasing-tips/README.md): telling optimizer
  artifacts from real features in a plan's pitch and yaw, and the experiments that tell them apart

Project notes: [TODO.md](TODO.md), and [PAPERCUTS.md](PAPERCUTS.md) for friction and missing
tools met along the way.

Run these from `solver/`:

```
cargo run --release -p academy --bin optimize                               # a course phase; usage in its module doc
cargo run --release -p etas -- plan RUN.traj.jsonl --course COURSE.json -o PLAN.tas   # also verifies
cargo run --release -p etas -- verify PLAN.tas --course COURSE.json
cargo run --release -p etas -- view PLAN.tas --course COURSE.json -o PLAN.png
```

Details by crate:

- [solver/crates/port/README.md](solver/crates/port/README.md): the mechanical port of MC
  26.2 movement, and its measured gaps
- [solver/crates/sim/README.md](solver/crates/sim/README.md): the faithful and generic flight
  kernels
- [solver/oracle/README.md](solver/oracle/README.md): Minecraft's own trajectories for fuzzing
  `port`, and the playback tests
- [solver/PLAN-FORMAT.md](solver/PLAN-FORMAT.md): the plan format the solver writes and the
  mod plays

## see also

- [elytrasim](/Users/josie/programming_local/elytrasim): where the theory work is
- [elytra-vario](/Users/josie/programming_local/elytra-vario): a mod that renders a hud with various results from the theory work.
- [emc-replay](/Users/josie/programming_local/emc-replay): a mod for rendering replays we grab with minescript from emc.
- [undeploy](/Users/josie/programming_local/undeploy): a public client mod that ends the elytra glide a fixed N ticks after landing (`/undeploy`); the logger records its decisions as `U` records.
