# EMC course rules (measured)

From the logger, 2026-10-20 01:41–02:06 (EMC, ~80–110 ms RTT). The server acts once
per tick, and its tick phase against the client's holds within ~5 ms over a 25-minute
session (it wanders up to ~30 ms over hours: overnight log of 2026-10-20 02:50–08:50), so a
response to a packet arrives in one of two delay bands one tick apart (about 120 and
170 ms after the send here). Fit regions with that in mind: a fixed-width delay window
gives false contradictions.

- **An unfocused client runs ticks in pairs.** At the 10 fps background/inactivity
  limit, two ticks run in each frame about 1 ms apart, then nothing for ~100 ms, so the
  moves go out in pairs too. Server timing results from such a run don't carry over to
  focused play. why? the overnight 2026-10-20 log ran like this after its first minute.

- **Boosters set your velocity to `speed × look` of one move you sent, bit for bit.**
  The look is Bukkit's `getDirection` (double trig of the float rotation, yaw wrapped);
  each axis is then clamped to ±3.9 and truncated to 1/8000 (the pre-1.21.9 velocity
  packet), and LpVec3-quantized (ViaVersion re-encoding it for 26.2):
  `etas::booster::payload`. All 206 booster velocities of the 2026-10-20 01:58 alpine
  log reproduce exactly, 5 of them a tick or two late (lag); `python3 tools/boosters.py scan`
  found such boosts on 14 maps (logs and replays up to 2026-11-02), speeds 1.4–9.5 b/t,
  and the clamp binds on classic urban slop's 5 b/t pads. The move is the one whose position was inside; the velocity acts on the
  physics of the tick `delay` after that move's tick, one server tick after the move's
  tick-end reply (which brings the booster sound on the first boost): 3 or 4 by session,
  the two bands above. Near a server tick edge it can switch within one pass (3 of 265
  alpine boosts). Ring frames are solid blocks.
- **Which ticks of a pass boost is not a function of your moves.** In a pass (moves
  inside the booster's box on consecutive ticks) the first boost comes within 3 ticks of
  entering, the 2 ticks after it boost or not (78 of 124 did, alpine), and every later
  tick inside does (all but 1 of 142) until you leave; no tick outside does. why it
  matters: a plan can't know the 2 maybe ticks ahead, so it branches on them (the payload
  of each is known). Still so after EMC's fixes: alpine's ring_1, 2026-12-01 19:01-19:02 EST,
  hand flown, 6 clean passes `STT`, `STTT`, `S.T`, `S.T`, `STTT`, `STT` (`tools/boosters.py
  visits`, S the first boost, `.` a tick inside that didn't boost), delay 3 on 28 of 29 boosts.
  Standing in a booster doesn't follow this: it boosted every 10–25 ticks.
- **Booster volumes no longer exempt you from the ground kill.** Before EMC's fixes, standing on
  the second alpine booster's gold blocks without gliding did not kill you for up to 8.7 s (at least
  one other booster did the same). On 2026-12-01 19:02 EST, 6 of 6 landings in the gold ring's box
  (x -2 to 1, z -72 to -62) and 4 of 4 in ring_1's died 122-127 ms after the touch on most (about
  400 ms on 3), as on any ground.
- **Hard wall hits overwrite your velocity, ~3 ticks late (vanilla).** The server runs
  its own copy of your elytra physics; when it loses > 0.3 b/t of horizontal speed in a
  collision, `LivingEntity.handleFallFlyingCollisions` deals fly-into-wall damage,
  `markHurt()` follows, and `ServerEntity` sends the server's velocity to you as if it
  were knockback. The client applies it on arrival, so with ping it replaces the
  velocity of a later tick. Alpine log: 24 of 36 such hits echoed (the misses fit the
  10-tick damage cooldown), 4 of 21 smaller ones. A physics replay has to apply it.
- **A plan can hit a wall only on the server.** The server's copy moves from the pose you
  just sent by its own velocity, about `p_t + v_t`, where you fly to `p_t + v_(t+1)`, so in a
  turn past a corner its box can hit what yours clears. A smaller loss is silent: that axis of
  its velocity zeroes and stays wrong, so later hits vary by attempt. Creative takes no damage
  and gets no echo, so singleplayer won't show it unless you read the `X` records. Academy's
  aborts of 2026-11-05 02:39 were this, at plan ticks 267, 584 and 617. `Opts::server` keeps
  that box clear, and `p_t + v_(t-1)`, a copy a tick behind, which is where all 8 aborts of 25
  flown on 2026-11-05 03:14 hit. `tas` prints any hit left and fails on it.
- **Timer** is wall-clock time between the "Timer started!" and "Course complete!"
  moves, rounded to 0.02 s: five identical 647-tick runs gave 32.34 or 32.36
  depending on whether that interval was under or over 32.35 s.
- **The number in the chat is the true time, in whole ticks.** Its digits below a tick are
  noise: the timer is wall-clock, up to 0.03 s off a whole number of ticks (academy: 31.22 s
  for 625).
- **The timer now starts on the first move outside the start area, and the finish fires on the
  first move inside the finish; a block change no longer matters.** EMC fixed the rule in the two
  bullets below after lqmbda's report of 2026-11-08. Rerun of their academy probes (the same `b7`,
  `f1` and `f4` plans, queued as `z00`-`z28`), deftenvy, 2026-12-01 18:13-18:24 EST, ~62 ms: the
  timer chat answered the first move outside on 28 of 29 flights, 2-6 moves before the
  block-changing move the old rule picks; the other one came 17 ms late and fits either. The
  finish answered the first move with z >= -100 on all 14 that finished, 1 move before the old
  rule's, with academy's fitted y 199 and z -100 faces, so those faces hold under the new rule. The
  solver judges by these rules by default and by the old ones with `etas --old-rules`
  (`etas::course::Era`); `tools/fit_course.py` still fits from old logs only. The two bullets
  below are the old rule, for reading old logs and replays.
- **Until the fix: the timer starts on a move that changes your block while your previous position was outside
  the start area.** As of 2026-11-05 23:05 EST, academy, with faces y >= 199 and z >= 205: exact
  for 253 of 270 logged timer starts, and the other 17 all predict an earlier move (a late chat, not
  a wrong rule). "First pose outside" gets 0 of the 153 prompt ones. So a slow exit runs on outside
  the box until the next whole-number crossing on any axis: a fall at x, z fixed fires at y < 198,
  which reads as y >= 198 if you assume the first pose outside. The message comes straight from the
  move handler, one ping after that move (age within 3 ms of the ping on most, unless the move
  lands in tick work, see below; it doesn't wait for the tick-end flush), and repeats of one plan fire on the same move. Flown out of sample at 2026-11-05 23:30 EST:
  14 of 14 new passes fired on the move this picks, up to 6 ticks after the first pose outside
  (5 checked against poses predicted before flying, 9 against the poses they sent). `/etas queue`,
  `tools/probe_timer.py`. It holds at a spoofed ping too (14 of 14 at about 106 ms measured, /pingequalizer
  at 150).
- **Until the fix: the finish is the same rule the other way round: a move that changes your block while your
  previous position was inside.** Academy, 2026-11-05 23:55 EST, with z >= -100: 7 of 7 passes
  predicted before flying at normal ping, 5 of which "first pose at z >= -99" gets wrong, and 4 of 4
  straight re-flights. Slow passes bracket z_min to (-100.20, -99.75]. So a run at z -100.07 then
  -98.73 finishes a move later, and the 38.44 s run that passed -99.55 at y -56.67 without finishing
  was just in one block until z crossed -99. x and y faces aren't found: it fired at x -7.26 to
  -1.68 and y -55.3 to -53.4 on these flights. `lqmbda`'s chat lags, so judge its finishes by
  the action bar.
- **A time is the realtime between the two moves that fired, as the server handled them,
  rounded to 0.02 s.** 14 clean academy runs, 2026-11-06: shown minus the gap between sending
  those moves is within 13 ms (mean 1.6, sd 6.4, about what rounding gives), while shown minus ticks x
  50 ms reaches 40 ms. The replies come a median 1.8 ms past the ping (max 8.3), so at this tick phase
  they don't wait for a tick. Most of the difference from whole ticks is the client's send timing:
  sends happen in frames, so they move with frame rate, while the network hardly varied.
- **A move that lands in tick work has its timer chat held until the work ends, the way a
  main-thread reply is.** Same session plans, `deftenvy`, 2026-11-06 at about 62 ms: moves 4.6 ms
  before the tick-end flush got chats a median 6.1 ms late (27 flights, min 2.1), moves 21 ms before
  it got 1.9 ms (14 flights), and tab-completion probes jumped the same way over the last 9-10 ms of
  the tick. So chat lateness is the wait plus the usual ~1.5 ms. Handling on the main thread is the
  plain reading. **The start clock waits too:** the action bar's ms value dates the reading, and it
  moves 0.86 +- 0.12 ms per ms of wait over those 41 flights plus one (1 = waits fully, 0 = read on
  arrival). Finished runs agree: over 22 `academy_535` runs, shown minus send gap falls -1.06 +- 0.29
  ms per ms of start clock delay, including a 26.72 whose start clock read 24 ms late. The finish
  chat waits as well (8.0 ms late with moves 5-9 ms before the flush, 2.5 ms outside the band), but
  the finish clock is open: over 33 runs the fit per ms of finish wait gives -0.15 +- 0.44 with the
  band at 9.5 ms and 0.39 +- 0.39 at 11 ms, where waiting is +1 and arrival is 0. Rounding to 0.02 s
  is most of that error, and only 2 of those finishes clearly missed the band. To stay out of the
  question, keep moves well before the band, and mind the drift (see tick-phase.md). `tools/tick_wait.py`
  places chats, probes and the clock in the tick, and its `--ping` shows whether the ping moved, as
  the phase can't be read while it does.
- **With moves at the flush, the send gap picks a run's rounding.** 14 of 14 `academy_535` runs
  with mod 0.5.4, 2026-11-06 01:35-01:42 EST, moves within about 5 ms of the flush: 535 ticks, send
  gap 26746.8-26755.1 ms, shown 26.74 for gaps up to 26748.4 and 26.76 from 26748.7. Send gap minus
  ticks x 50 ms has sd 2.6, against 13 under the AFK frame limit, so that tightening is mostly the
  patch and not the phase. Deeper in tick work the send gap stops picking it (5 of 8 runs at
  01:50-01:57, ping spikes in that batch), as a late start clock moves the time.
- **`academy_535` aborts have at least two causes, so don't blame ping alone.** Ping spikes fit one
  batch: 6 of 14 flights left the plan by 0.07-1.4 blocks at scattered lines, each with a spike of 162 ms
  or more in its last 8 s (2026-11-06 01:50 EST). But at 02:00, 3 of 16 left it at line 611 by the
  same 1.51 blocks with ping at most 102 ms, and 1 at line 390 with a 218 ms spike. Lines 610 and 618
  aborted by 1.2-1.5 blocks before mod 0.5.4 too. Cause of the line 611 group not examined.
- **Timer chat lateness differs by session or account, and phase doesn't explain it.** In 19 logs
  on `lqmbda` (2026-10-31 to 11-04, hand flown) the median chat is 15-24 ms late at every phase,
  against 1.4-10.2 ms in 7 logs on `deftenvy` (11-04 to 11-05), one of them between `lqmbda` logs on
  the same mod. But on 2026-10-20 `deftenvy` shifted about 10 ms within an hour, though those logs
  have no pings to rule out a ping change. Not settled; don't take a late chat as proof of tick work.
- **Minecraft's `inactivityFpsLimit: afk` changed that timing during playback before mod 0.5.4, when
  playback didn't count as input, so check it when reading older logs.** `FramerateLimitTracker` (26.2) caps at 30 fps 60 s after the last input and 10 fps after
  600 s, and input means a key, mouse button, scroll, or mouse move in the active window. Moves are
  48-53 ms apart uncapped, 33/67 ms at 30 fps, and 100 ms apart in pairs at 10 fps, when a reply
  can't say which of a pair it answers, so don't time rules at 10 fps. The logger records keys but
  not the mouse, so a log's time since the last key only bounds idle from above.
- **Timer and finish events reach you a constant delay after the pose they judged.** As long
  as the timer chat's delay: on academy, 2 ticks for 170 of 199 timer starts in the
  2026-11-03 20:52 log, 5 for 87 of 90 in the 1.21.11 replay. The action bar shows
  `Time: X   Best Time: Y` each tick and a blank line at the stop, which is on that delay.
  "Course complete!" can come later, by account, in every replay up to 2026-11-04: `deftenvy`
  0 ticks after the blank on 676 of 677 finishes; `lqmbda` 3-5 on most of 225; another
  player's client 3-5 on all 5. So `fit_course.py` uses the number from the chat and the blank
  line's tick, not the chat's tick.
- **Region faces are mostly whole numbers of the feet position, with no hitbox offset.** Refit
  2026-11-06 with the two rules above: academy y >= 199, z >= 205, finish z >= -100; burrowed grove
  finish x <= -35; downtown -51 <= x < -27, z < -64, finish z < -91; alpine z < -124, finish
  y <= 185, z >= 208. Fits under "the first pose over the face fires" had some of these a block off
  or not whole (academy's finish at -99.7, downtown's finish at -90.2, alpine's finish at y 186). Some
  faces still don't fit whole, by less than 0.06: burrowed grove x >= [-5.995, -5.955], downtown y in
  [86.41, 86.99] and [98.945, 98.995]. why it matters: at normal exit speed one tick of travel
  is ~1.5 blocks, so a wrong delay makes a wrong face look just as good.
- **Fast runs can leave two whole numbers in a face's bracket, so `fit_course.py` sets those by hand
  from something else.** academy z >= 205 (slow probes), burrowed grove finish x <= -35 and downtown
  z < -64. The last two are just what makes each course's one tape come out at its shown time, so
  that tape doesn't test them. Slow passes with `deftenvy` would.
- **Canyon's start area is one box; its finish is a staircase of block columns, symmetric about z 44.**
  Start area, fitted 2026-11-07 from 400 local timer starts on three accounts: x < -266, 168 <= y < 178,
  z >= 164; its faces predict the firing move at a steady lag in 392 of 400 (a late message the rest),
  2 ticks on most sessions, 3-6 for Luna, 8-10 ping spoofed. Moves that don't fire, then do: x -266.04 to
  -265.996, y 167.998 to 168.008 and 177.993 to 178.006. Not found: x_min and z_max (walls and barriers
  near x -294 and z 199 stop you first). The finish is y < 5, 34 <= z < 55, and x at least

  | z rows | 34-35, 53-54 | 36-37, 51-52 | 38-40, 48-50 | 41-47 |
  |---|---|---|---|---|
  | x >= | 495 | 494 | 493 | 492 |

  (`course.json`'s finish: a main box and three `also` boxes). Measured 2026-11-07 13:30-14:30 EST with
  deftenvy flights that glide east along one z row slower than a block a tick
  (`courses/canyon/src/bin/finish_map.rs`), so the moves they send are under a block apart: 32 flights,
  rows 35-55, two to four of rows 36, 40, 48, 52, 54, at y from -6.8 to 4.2 with no sign y matters. The
  rule predicts the finish tick of all 25 flights without network bursts exactly (next bullet). Logged
  finishes before agree: at z 43-46 moves from x 491.996 don't fire and from 492.004 do; y 4.05 to 5.02,
  z 33.96 to 34.59 and 54.89 to 55.02; row 55 stays outside to x 500.14. Not found: y_min and x_max (a
  move from x 500.58 fired; `course.json` puts the face a block past it). The finish building's blocks
  are symmetric about z 44 too. why it matters: a run that comes in off z 41-47 is a block or more short
  of the finish when it thinks it's in.
  **The staircase holds under EMC's fixed rule, so it isn't a curve rounded to blocks.** The old rule
  judged only block-changing moves, so it could only find whole faces in whole rows. Rechecked with
  deftenvy, 2026-12-01 ~20:00-21:00 EST, ~63 ms: 22 slow glides east at a held z (within 0.08), 34.8
  to 53.8 on both sides of each step, every move 0.25-0.45 blocks from the last
  (`courses/canyon/src/bin/finish_shape.rs`), each flown twice with the same result. Every
  bracket (last move outside, first inside] holds the staircase's whole number, and the face doesn't
  move within a row: z 40.2, 40.5, 40.8 all give (492.94, 493.05], z 41.2, 41.5, 41.8 (491.90,
  492.07]. It jumps a whole block between z 40.8 and 41.2, 47.8 and 48.2, and 50.8 and 51.2. Not
  rechecked: the z 34 and 55 faces, and the steps at z 36 and 38 to finer than 36.2 and 37.5-38.2.
- **The finish seems judged once per server tick, so network bursts make it fire late.** When the
  connection stalls, several moves reach the server in one tick, and the finish fires on the move after
  the burst. Same plan (`fmap_54`), same poses: on a clean connection it fired from x 495.44; with action
  bars arriving in bursts every ~180 ms it fired from 497.78, the moves from 495.44-497.17 having gone
  out 3-4 server ticks before the finish tick. All 7 burst flights finished 1-4 ticks late, none early.
  To check a flight: the action bar's `Time:` should arrive every ~50 ms up to the finish; gaps over
  ~70 ms mean bursts.
- **Leaving the start area without gliding starts the timer and kills you within a tick, before and
  after EMC's fixes.** The attempt lasts 0.002-0.135 s (7 on downtown, 2026-10-31 to 11-05) and
  0.035-0.060 s (15 on alpine, 2026-12-01 19:00 EST), each with "Timer started!" just before (super
  classic downtown's start area: -52 <= x < -27, 86 <= y < 99, z < -64).
- **The ground kill now runs every server tick: a touch outside the finish kills on the tick after
  the touch's, so only a slide of 1 tick into the finish counts, and redeploying never saves a
  touch.** EMC fixed the 5-tick check after lqmbda's bug report of 2026-11-07. Rerun of the two
  probes below, canyon, deftenvy, 2026-12-01 18:00-18:07 EST, ~145 ms touch to glide-off, the same plans
  queued (`k00`-`k21` in `queue/done/`): slides with 1 tick from the touch to the finish finished 3 of
  3; 2, 3, 4, 5 and 6 ticks were killed 3/3, 2/2, 2/2, 2/2 and 1/1, and the redeploys and their
  controls 9 of 9. Every kill chat came 126-146 ms after the touch's move went out, just before that
  touch's glide-off (the old check spread it over ~50 ms steps up to 4 ticks later), so the
  redeploys never got to press. The solver spares 1 tick by default and the
  old 5-tick grace with `etas --old-rules`. The three bullets below describe the old 5-tick check; their
  measurements still read old logs and replays.
- **Until the fix (2026-11-07 or later, by 2026-12-01): the ground kill isn't sent at the touch: a
  check every 5 server ticks sends it, and it kills a player who isn't gliding then.** Nothing is in flight before then, so reaching a spared place first
  (the finish, a booster) or gliding again means no kill at all (redeploying: two bullets down).
  In 33 logger logs, 2026-10-20 to 11-07, all courses, in-flight touches (a ground move after 20 or more
  airborne ones) that ended in "Your attempt lasted": the kill chat comes spread evenly 0-4 ticks after
  the glide-off (2026-11-04 04:20 log: 86/61/77/58/66). Counted on the server's tick grid (a `set_time`
  arrives every 20 ticks), these kills fall on one residue mod 5 per session, 85-95% of them (2026-11-06
  04:54: 113 of 130), the residue changes between sessions, and mod 20 they split evenly over four
  residues, so the period is 5 ticks. Other kills (walls, walk-offs) spread over all 5 residues. One log,
  2026-10-20 02:50 (593 kills), mostly comes 2 ticks *before* the glide-off; not examined.
  Scripts were throwaway (`/tmp/gk`); the method is enough to redo it.
- **Until the fix: a ground touch outside the finish kills unless the server has a pose inside the finish soon enough,
  and surviving isn't finishing.** Canyon, deftenvy's queued probes 2026-11-07 05:12-05:33 EST
  (`courses/canyon/src/bin/probe.rs`, `finish_test.rs`; normal ping, 64 ms round trip), sliding on the
  y -9 floor into the box at z 45-47, by ticks from the touch to the first pose with x >= 492
  (finished/killed): 1 tick 6/0, 2 ticks 6/0, 3 ticks 2/4, 4-6 ticks 0/18. The replays before, by ticks
  from the touch to the block-changing move out of the box, normal ping, Luna, ping spoofed with messages
  8-10 ticks late: 2 ticks 7/0, 18/0, 4/0; 3 ticks 2/2, 9/1, 2/0; 4 ticks 0/2, 2/1, 3/2; 5 or more 0/0,
  0/2, 0/9. That's the 5-tick ground check (bullet above). On server ticks (one `set_health` a tick;
  a move's tick from its send time, the round trip and ~20 ms of tick work): a run is killed if a check
  runs after the tick that handles the touch and before the tick that handles its first move inside the
  finish (the finish of the bullet above; the "x >= 492" counts here used the old box). That fits 52 of
  56 probes; the misses are two flights whose `set_health` came in bursts and two c000-path ones. So,
  with random phase, a run survives 1 server tick from touch to entry always, 2 ticks 4 in 5, 3 ticks 3 in
  5, 4 ticks 2 in 5, 5 ticks 1 in 5, 6 never. Identical flights got different outcomes because this
  session's moves sat on the server's tick edge (server wait near 0), so which tick handled a move was a
  coin flip. A second batch, 2026-11-07 14:35-14:56 EST (48 queued slides with 2-6 ticks to the
  finish, `probe --write`, moves ~33 ms clear of the tick edge), fit the rule 48 of 48 and settled the
  rest: a check on the touch's own tick spares (one flight with the check there and 5 ticks to the
  finish finished), and so does one on the tick that handles the first move inside. The check's
  residue mod 5 is fixed for a session, and queued plans start at nearly the same phase each time
  (17 flights in a row had the check 2 ticks after the touch), so repeats aren't independent; a plan
  that read the phase could time a touch to survive up to 5 ticks. Once a run survives that, it isn't
  killed later, but it only finishes on a block-changing move from a pose inside the finish, on the ground
  or in the air, at any time: walks started 0, 6 and 12 ticks after the glide-off each finished on the
  first block line they crossed. (Under the current rules the first move inside finishes it, so the rest of
  this sentence is history.) A run that stops inside without such a move stays on the clock, neither
  finished nor killed, until it moves; a jump changes the y block and finishes it. In the replays the move
  that finishes is often the one the client sends with onGround false on the tick the glide-off lands.
  Lifting off alone doesn't save a touch: of 3 real bounces (airborne and still gliding on the client
  after the touch) only 1 finished, since the server ended the glide; redeploying does (next bullet). Runs that look like they lift off late are a recording artifact: `ground` reads
  0 for that one tick, with y still on the floor. Every touch loses its glide on the server, and each
  attempt ends with exactly one message, finish or kill. The glide-off lag is the same for finishes as
  for kills, so these weren't perfect ebounces ([ebounces.md](ebounces.md)). Spoofing delays the kill's
  arrival, not the kill, so the client flies on past the box and sees "Your attempt lasted" instead.
- **Until the fix: redeploying saved a ground touch if the server had you gliding again before the next check.** A
  vanilla client can only redeploy once the server's glide-off arrives (the fall-flying flag is the
  server's), so the redeploy reaches the server a round trip and a tick or two after the touch, and
  each ~50 ms of round trip costs about a tick. Canyon, 2026-11-07 14:58-15:04 EST, deftenvy, 62 ms
  round trip (`courses/canyon/src/bin/redeploy.rs`: touch the terraces under the start at x -229 to
  -222, y 141-142, jump the next tick, redeploy on the glide-off with a hand-added `@react`): the
  server handled the redeploy 4 ticks after the touch every time. 24 of 24 fit "killed by a check
  after the touch's tick and before the redeploy's": the 11 with a check 1-3 ticks after the touch
  died at it, the 7 with checks at 0 and 5 or at 4 and 9 lived through every later check, and the 6
  controls (same jump, no redeploy) died at the first check after the touch's tick, airborne. So the
  check asks "gliding now", not "on the ground now" or "touched since the last check". At that ping
  a touch survives 2 in 5 at random phase, and the gap to the redeploy plays the role of the gap to
  the finish in the bullet above. `etas verify` doesn't model it: its ground rule spares only the
  finish grace, and it refuses a `@react` window for a touch outside `ground_allowed`.
