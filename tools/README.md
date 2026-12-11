# tools

The Python side: it reads replays and logs, and writes the tapes, world files and course files
the [solver](../solver/README.md) reads. The directory is flat, so its modules import each
other; run them from anywhere.

Flashback replays live in `<profile>/flashback/replays/`, plans in
`<profile>/elytra-tas/plans/`. To fly a recorded run:

```
python3 tools/extract_run.py REPLAY.zip --list              # completed runs in a replay
python3 tools/extract_run.py REPLAY.zip -o NAME.tas         # last completed run -> tape
/etas play NAME runs=1                                      # in game, on deftenvy
```

## Readers

- `flashback.py`: Flashback replay reader (chunk/action format, local player poses,
  chat/title text, shared flags, held slot)
- `players.py`: every player a replay saw, one `Life` per spawn; its docstring says how
  remote poses differ from local ones (`python3 tools/players.py REPLAY.zip [--dimension D]`)
- `world.py`: the blocks the client had at a replay tick (block updates applied,
  unknown space explicit, `min_y` from registry data)
- `netlog.py`: reader for the mod's logs; its docstring is the format spec
  (`python3 tools/netlog.py LOG.tsv.gz --timeline`)
- `physics.py`: MC 26.2 elytra physics, float-faithful, for `extract_run.py`'s check (needs numpy)

## Extractors

- `extract_run.py`: finds runs, reconstructs per-tick inputs, writes a `.tas` tape and
  checks every gliding tick against elytra physics
- `log_tape.py LOG --tick C`: a tape from a logger log's attempt, its real inputs
  (`extract_run.py` fits them from a replay)
- `probe_timer.py QUEUE/done`: where the timer (`--finish`: the finish) fired on each probe flown by `/etas queue`
- `boundary_poses.py [FLIGHT]`: a flight's poses against the block grid at academy's timer
  start and finish
- `tick_wait.py LOG... [--ping] [--runs]`: your moves' phase in the server's tick, and whether
  timer chats and clocks wait for tick work
- `extract_world.py REPLAY.zip --tick T [--bounds X0 Y0 Z0 X1 Y1 Z1] -o OUT.world.gz`:
  writes a world file for `solver/` and prints a coverage report; its docstring is the
  format spec
- `export_save.py COURSE_DIR/course.json -o SAVE_DIR`: converts the course's cached
  blocks to a Minecraft 26.2 singleplayer save, opening in spectator mode at the
  start. Unrecorded terrain is void; entities, sign text, and EMC course logic
  aren't included. Refuses to overwrite an existing save.
- `segments.py COURSE_DIR REPLAY... [--tapes]`: cuts every player's attempts out of those
  replays and times them against the course's tape, into `runs/segments.jsonl.gz` and
  `runs/splits.md` (start-area exits, best stretch between gates, who covered what);
  `--tapes` writes local finished runs to `runs/seeds/`. Remote players' stretches are
  rough; see its docstring.
- `grabs.py [REPLAY...]`: every `/emcreplay` viewing in the replays (as `/etas grab` makes them):
  the replay player's poses, gaps, and how much of its route's chunks were received
  ([docs/grab.md](../docs/grab.md))
- `timer_runs.py OUTDIR --dimension D --start-box ...`: every attempt on a course that started the
  timer, from every replay, local and remote, each flight once; its docstring has the format.
  Needs no course file. In `solver/courses/canyon`, `plot_runs` draws them, and `partition.py` sorts them
  into completed runs, incomplete attempts and probes (`plot_partition` renders what it rejects).

## Course fitting and checks

- `fit_course.py COURSE -o OUT.json`: fits a course file (EMC's rules for one map) from
  replays and logs; its docstring is the format spec
- `check_runs.py`: checks that every completed run in the replays is in the model
- `boosters.py scan`: measures boosters from logs and replays
- `roughness.py`: how rough a trajectory's rotation is, to compare two builds of a plan
- `block_dump.sh`: regenerates `data/blocks-26.2.tsv.gz` from the MC 26.2 jar

## Routes and seeds

For a course's `routes` and `optimize` bins:

- `route_gates.py`: gates across a course and the recorded ways between them
- `route_hybrids.py`: seeds for trying a course's other routes (academy's stretches)
- `route_splice.py`: crosses polished flights at gates, taking each stretch from whichever
  flight did it best, for `optimize --hybrid`
- `route_cross.py`: crosses polished flights where they are in nearly the same state, for
  `optimize --hybrid`
- `beam_hybrid.py`: a beam library flight (from academy's t222) as a whole-course hybrid, for
  `optimize --hybrid` and `route_splice.py`
- `beam_stretches.py`: ticks per stretch between the routes' gates from academy's t222, for beam
  libraries and old flights, and the best of each stretch summed
- `run_classes.py FLOORS.jsonl SEGMENTS.jsonl.gz...`: sorts a course's attempts into classes by
  where they touched the ground before the timer started
- `start_states.py`: states a start could hand over from, for the `routes` bin's `start` phase
