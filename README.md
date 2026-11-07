# elytra-tas

Tool-assisted speedruns of elytra courses on [EMC](https://elytramc.net): compute a
min-time flight through a course, prove it against a port of Minecraft's movement code, and
fly it on the server. We fly on the alt `deftenvy`, with admin approval and a competitive
ban on that account.

The furthest along is academy: a 527-tick plan, predicted 26.35 s, descended from a captured
31.58 s run. [How it happened](solver/courses/academy/academy-history.md).

## The solver

[`solver/`](solver/README.md) is a Rust toolkit, not one solver. Each course gets a short
program in `solver/courses/<name>/` that composes tools from the library, and a plan counts
only once `etas verify` replays it under the port. The README covers why it is built that
way, the physics kernels, and the rules for adding tools.

```
replays ──> world + course files ──> course program ──> plan ──> etas verify ──> /etas play
            tools/                   solver/courses/                             mod/
```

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

## Flying a plan

The mod in `mod/` plays plans, and also logs what replays can't show. Build and install it
(the version is in `mod/gradle.properties`):

```
cd mod && ./gradlew build
cp build/libs/elytra-tas-VERSION.jar "$HOME/Library/Application Support/ModrinthApp/profiles/main/mods/"
```

Rename the previous version's jar in `mods/` to `.disabled` and restart Minecraft. Then put
the plan in `<profile>/elytra-tas/plans/` and, in game on `deftenvy`:

```
/etas play NAME runs=1
```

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
- [docs/logger.md](docs/logger.md): the network/tick logger: what it records, what its times
  mean, checking mixins without a client
- [tools/README.md](tools/README.md): the Python tools: reading replays and logs, extracting
  tapes and worlds, fitting courses
- [minescript/README.md](minescript/README.md): the older in-game scripts, mostly superseded
  by the mod

Project notes: [TODO.md](TODO.md), and [PAPERCUTS.md](PAPERCUTS.md) for friction and missing
tools met along the way.

## Related projects

- [elytrasim](../elytrasim): the theory work
- [elytra-vario](../elytra-vario): a HUD mod showing results from that theory
- [emc-replay](../emc-replay): a mod for rendering replays grabbed from EMC
- [undeploy](../undeploy): a client mod that ends the glide a fixed N ticks after landing
