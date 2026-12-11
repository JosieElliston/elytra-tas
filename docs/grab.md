# Grabbing leaderboard replays (`/etas grab`)

`/etas grab` watches EMC's leaderboard replays while Flashback records, so the recording holds each
replay's world and its player's flight. Mod 0.6.0.

```
/etas grab courses              # course names, from tab completion of /emcreplay list byCourse
/etas grab course Canyon        # every listed Canyon replay not grabbed yet
/etas grab all                  # every course tab completion lists
/etas grab status | stop
python3 tools/grabs.py          # afterwards: find the viewings in the recordings, and check them
```

For each course it runs `/emcreplay list byCourse NAME` and reads each line's
`/emcreplay viewname ID` click. Then, for each replay with no `finished` row in
`<profile>/elytra-tas/grabs/index.tsv`, it views the replay. If it sees `Paused` for 2 s it uses
the Resume item. It uses the viewer's Teleport item whenever the replay's player is out of sight
(every 1 s) or more than 24 blocks away (every 0.5 s). It waits for `[Replay] Replay finished.`
and the hub, and uses Leave replay if the hub doesn't come. Each viewing appends a row to the
index: its outcome, how long the player was in sight, and how many teleports it took. Delete a
replay's rows to grab it again. The logger marks each step as `P grab` records.

- **It only drives `deftenvy`, and refuses unless Flashback is recording (and not paused).** why?
  it uses items and teleports, which are player actions (AGENTS.md). Without a recording, the
  viewing leaves nothing behind.
- **Watching passively leaves holes, and that's what the teleports are for.** Viewings from before
  the grabber (2026-11-01, by hand) mostly covered only 27-40% of the replay player's poses with every
  chunk column within 2 chunks received (`tools/grabs.py`). The speedchecker and absent abyss
  viewings of 2026-11-04 and 11-07 covered 100%.
- **Untested against EMC as of mod 0.6.0.** Not yet checked live:
  - whether the Teleport item teleports to the replay's player directly or opens a menu. If a menu
    opens, the grabber clicks the slot named after the player, else it closes the menu.
  - whether tab completion of `/emcreplay list byCourse` returns whole course names.
  - whether the replay HUD line arrives as chat or as the action bar. Both are read.
- **A replay starts after its timer started, so it has no start.** Starts come from our own
  flights or from `data/foreign/luna`.
- **`/etas play` and `/etas grab` refuse to run at the same time.**

`tools/grabs.py` finds viewings by their `Playing replay: ID` chat line. For any `/emcreplay`
viewing, grabbed or not, it prints the player's poses, the longest gap between them, and
coverage. It also lists index rows whose viewing isn't in the replays it read.
