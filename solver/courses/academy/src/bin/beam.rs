//! Phase `beam`: flights from the start room's door to `g2` (the shaft after the turn east) by a beam over the real
//! dynamics ([`etas::search`]), along a route given by hand-placed waypoints and with no human seed, then DDP from
//! the flights it finds.
//!
//! - `field`: the free-space distance to `g2`, and along the 527 its distance, speed and the ticks it has
//!   left, to `runs/beam/along.csv`, for the time-to-go estimate.
//! - `run NAME [key value]...`: the beam and its polish, to `runs/beam/NAME.json`. Keys: `width`, `hold`,
//!   `quota` (cell blocks), `vquota` (its velocity cell), `per` (flights per cell), `spread T` (the first T ticks of a beam keep its survivors round-robin over cells of `scell` 1 block and `svcell` 0.05 b/t, as `etas::search::Opts::spread`; not the suffixes), `pextra P,...` (more pitch targets, degrees), `afloor` (the least cosine of pitch `arc` divides by, as `etas::search::Opts::arc_floor`), `pstep` (pitch degrees a tick), `tau` (ticks: pitch and yaw rate
//!   carried between steps by `etas::search::Carry::Damp`), `ramp` (flag: by `Carry::Ramp`), `rough` (ticks per
//!   degree a tick: the score's charge for changes in rates, `etas::search::Opts::rough`), `snap` (flag: also primitives snapping pitch to level), `rel` (flag: also relative
//!   primitives, `etas::search::Prim::rel`), `speed` (the estimate's
//!   blocks a tick), `gain` (its ticks per block a tick of speed), `polish` (flights to polish), `price A[,B...]` and `pdelta` (the
//!   polish's price on rotation, `etas::solve::ddp::Rate`: weights, solved in turn each from the last, and its
//!   delta in radians; yaw's part faded by pitch, `Rate::fade`, unless `nofade`), `prims`
//!   (`coarse`, `fine`, `smooth`: `fine` with pitch down to 90, or `none`, for `rel` alone), `energy` (flag: score by energy, `eff` its fraction), `rcell`, `slack`, `rfrac` (the
//!   reserve: see `etas::search::Opts::reserve`), `through K` (score by a field through the north wall's
//!   opening `K` only, as `field` lists them), `history` (flag) and `ahead T` (diversity by class, as
//!   `etas::search::Sides`; `reach`, `cper` flights a class, with `slack` and `rfrac`), `route K` (score by the
//!   field route `K` was found in, as `routes`; `radius`, `by`; with `corridor C`, by true distances within `C`
//!   blocks of the route and `outside` times them beyond), `waypoint K` (route `K` of `of` routes: its point
//!   nearest a wall (`byfree`: with the least free space within `pinch` blocks) of those at least `apart` blocks
//!   from the others, `w`; scored by the free distance through `w` until a move passes within `pass`
//!   blocks of it, then by the free distance), `via X Y Z` (repeatable: hand-placed waypoints, passed in order,
//!   scored likewise; with `ball`, each a ball of `wr` blocks (1.5), scored by the free distance through any of
//!   it and on through the rest, and passed on entering it), `near R` and `extra E` (every field's steps within
//!   `R` blocks of a wall cost up to `1 + E` times more; for the open field and `via`), `taut K` with `follow M` (follow route `K` of `runs/beam/taut.json`: `corners`, its corners as
//!   waypoints, one within `gap` blocks of the last kept left out; `needed`, only the corners the free descent from
//!   the last waypoint misses by `pass`; `corridor`, as `route`'s `corridor`).
//! - `routes [k K] [radius R] [by B]`: `K` alternative free routes from the door state by the penalty method
//!   (each the shortest under weights raised by `B` within `R` blocks of the routes before it), to
//!   `runs/beam/routes.json`.
//! - `taut [key value]... [view]`: routes in position space by `etas::search::taut`: grid paths from the door
//!   state under random weights, pulled taut, merged unless an obstacle at least `width` blocks wide lies between
//!   them; to `runs/beam/taut.json`, listed with the north wall's opening each passes (as `field` numbers them).
//!   Keys: `samples`, `sigma`, `scale`, `seed`, `margin`, `width`, `rounds`, `sweeps`. With `view`, the shortest
//!   through each opening drawn over the world, `runs/beam/taut_*.png`.
//! - `between I J`: how wide an obstacle lies between routes `I` and `J` of `runs/beam/taut.json`.
//! - `full NAME [key value]...`: the beam from the door state to the finish, scored through the gates of
//!   `runs/routes/open.json` and any `via` (see `beam/full.rs`), its finishes polished to the finish, to
//!   `runs/beam/full_NAME.json`; the best feasible one flown with port after the 527's way to the door, as
//!   `runs/relax/beam_NAME`, for `ideas finish` and `slabland join`. `run`'s keys (not `through`, `route`,
//!   `waypoint`, `taut`, `ball`, `energy`), and `horizon` (the score's: see `beam/full.rs`, 115), `look T` (read
//!   the distance `T` ticks of coast on), `arc` (yaw rates as the look's sideways move on the sphere,
//!   `etas::search::Opts::arc`, and pitch down to 90), `from T` (start at the 527's state `T` ticks past the door; nothing flown),
//!   `cap` (ticks the beam may take, 700), `every N` and `show` (print every `N`th step, and its best states),
//!   `keep K` and `apart` (the library), `lib A,B` with `est` (`527`, `free`, `lib`: nearest state in a `tube`,
//!   else `free`; `table`: the best of the library flights' tables), `eff`, `ahead`, `marky` (`free`'s), `snap` and
//!   `tails` (tails taken within `snap`, up to `tails`), `pad` (blocks round the 527's path, 14), `gatepad`
//!   (blocks each gate's window is widened by, 10), `libdebug`, `liberr` (the score's error along each library
//!   flight), `diag` (each step's kept scores against how their lineages ended, every finish counted, and the
//!   library's best flight's score there) and `trace T,...` (the lineage of the best kept at tick `T`, to its end).
//!   `seg N` (with `lib`): N rounds of improving the library by segments instead of one beam (`beam/full.rs`
//!   says how), its library written to `runs/beam/library/NAME.json`; with `seglen` (60), `minseg` (8), the
//!   rejoin's `rpos` (0.5 blocks), `rang` (5 degrees), `slower` (0.02) and `smax` (0.4 b/t), `credit` (30),
//!   `stitch` (16) and `stapart` (0.1), the suffix (`suffix shift`, default: `seam` ticks, 60, solved onto the
//!   rejoined flight's state `kmax` (6) down to `kmin` (-15) ticks on; `chain`: windows of `chainh` (20) ticks
//!   solved onto its position, velocity free (`chaindir`: and heading, `etas::solve::ddp::Goal::Aim`, over
//!   `dirscale`), until within `vtol` (0.03 b/t) of its velocity, then onto its whole state; `guess527` seeds
//!   `rejointest`'s chains with the 527's controls, which stop where a window can't land at `ckmin` (0) or more;
//!   `grow`: as `chain`, but a stuck chain backs up `backup` (8) ticks and beams again from there (width
//!   `subwidth` 1000, up to `subseglen` 150 ticks, no rejoin before `subminseg` 30, its best `subpick` 4 distinct
//!   rejoins, recursing to `gdepth` 2 for the best `nrec` 2), `growtest` and `growdebug` with `rejointest`; `follow`: a beam of `fwidth` (64) held to
//!   `ftube` (1) of the library, `fscore` and `fpen` (4); `seam` with `exactjoin` and `rejoin` (0.5): the old
//!   way), `npol` (4), `libmax` (1000), `ntab` (40: tables scoring segments), `apart`, `temp` (1: branch
//!   weights), `carry` (0; `cgain` 0.02, `cback` 15, `cuses` 3), `nocut`, `noevict`, `recent` (0; `rtau` 5, `rpad` 10), `segsteps` (and `complete T,...`, `respawn T,K`), `hide527`, `seamprobe`, `allfails`, `seamloose`, `pursue` (0), `est blur` (`bsig` 0.5, `bmin` 0.05, `bpen` 0, `bcredit` 0), `est knn` (`bk` 16, `brad` 4, `bpd` 2, `btemp` 0.5), `knndebug T`, `price` (default 10,3 under `seg`), `seed`, `segdebug`, `followtest`, `rejointest T,...` (the
//!   527's state at T rejoined and seamed as a segment's end would be);
//!   `est near` scores by the nearest library state within `tube`, else the tables. `splits K` (the best K library
//!   flights' lag behind the 527 at the same distance to go, their energy, and how near the library comes to the
//!   527) and `looks A,B` (the 527's look and the best flight's, ticks A to B). For experiments only: `with527`
//!   (the 527 as one more library flight), `branch F,A` (every round off flight F at tick A), `segdiag` (each
//!   step, the 527's state scored among the kept, and the nearest kept to it).
//! - `libtest LIB TEST`: how well library flights predict others' ticks to go (`beam/lib.rs`).
//!
//! The full course (`full`, 2026-12-08; from the door the 527 takes 526.94 ticks; its distance to go falls as fast
//! as it flies everywhere, so it follows the fields' way):
//! - Scored by speed against the 527's at the same distance, every flight dies at the corner before g2 (t88-92): a
//!   lead in speed counted whichever way it pointed. Scored by energy against the height the 527 has `horizon`
//!   ticks on (as `run`'s `energy` to g2), flights pass the corner (521-522 at t104, the 527 526.9) and die in the
//!   shaft past g2, too fast eastward to make its drop. From the 527's own states at t116, t140 and t222 alike the
//!   beam falls 10-45 ticks behind within 40-100 ticks, in the turns after dives; waypoints on the 527 every 30
//!   ticks don't help.
//! - Two causes found. The score's distance ignores where the velocity points (`look 6` halves the loss). And the
//!   527 turns while diving straight down, where yaw is free (98 degrees in a tick at t241; also t80-120,
//!   t280, t320, t440), which no primitive could: `arc` allows it (a yaw jump from a dive, tried first, did the same). With
//!   both, from t222: within 1.5 ticks of the 527 to t306, then behind again; best polished (`price 10,3`) 325.6
//!   against the 527's controls so polished 305.5. The 527's states still score better than anything kept, so the search, not the score, loses.
//! - A heuristic from finished flights (2026-12-08; all from the 527's t222 state, `prims fine arc look 6`; the
//!   library `keep K` writes, each flight polished): `libtest` (leave one flight out) finds the nearest library
//!   state already predicts ticks to go to 0.2-0.75 within a basin, and no correction (along the velocity, energy, a
//!   local linear fit) does better within a block; but two sets from the same state polish to 327-330 and 335
//!   (basins), and unpolished flights within 0.1 blocks differ by 6. Scores with no 527 (`est free`): the next
//!   mark's height (`marky`) reads 40 low to 50 high along the 527; the free path's height `ahead` blocks on, 10-15
//!   high, 35 near the end, and the beam finishes (polished 357.3, the 527's controls 304.9). Library tables (`lib
//!   libA est table`, libA's flights 327.0-329.6): about 20 high along the 527, smooth; the beam 332.0, worse than
//!   its library. Tails (`etas::search::beam_tails`) work (alone they follow a flight exactly) but are seldom
//!   taken. The world is the 527's path padded 14 blocks: library flights leave it, and padded 24 the fields find
//!   shortcuts where the course folds back (380.9).
//! - Why the beam loses its library (`diag`, `trace`, `liberr`; 2026-12-08, same setup): the score is not too
//!   pessimistic on the good flight but too optimistic on flights that can't make the next turn. At the dive and
//!   turn about 20 ticks in (the 527's t241), thousands of kept states read up to 7 ticks better than the library
//!   flight (`table`, `look 0`, which reads that flight exactly: 327.0 at every step), all with more speed toward
//!   the turn, and none has a descendant that finishes; the library would rank 2997th of 3000, nothing near it
//!   survives, and the beam ends at 413. `look 6` damps it (the beam 335) but reads the library 1.4 ticks rms
//!   noisier a step and up to 6 high where it swings wide of the fields' way (t204). The 527's own table does the
//!   same: the 527 reads within 0.5 of its 304.9, but leaders reading 302.9 at t20 die, and the beam ends near
//!   327. Most leaders' lineages end within 3 steps, outscored by their cousins, not at walls; at almost every step
//!   just 1 of the 3000 kept has any finishing descendant.
//! - Segments (`seg`, 2026-12-08; `lib libA est table`, `prims fine arc`, no `look`): 120 rounds (6.5 min, 3.9 GB
//!   peak) take the library's best from 326.98 to 316.91 (the 527 from there: 304.9); 300 more (15 min, from
//!   that library, `seed 2`) to 310.99, in steps with plateaus of up to 75 rounds, still falling. Rounds branched
//!   near t0-40, t80-120 and t240-280 often find no rejoin (52 of 300). Two things stitching needed: replaying
//!   the rejoined flight's controls from a state 0.15-0.5 off hits a wall 10-35 ticks on (so `seam`), and the
//!   polish of a clean stitch can end under the loose margin (so the stitch itself is kept if better).
//! - Where segB's best (310.99) loses to the 527 (`splits`, `looks`; 2026-12-08): on the 527's route throughout
//!   (within 1.6 blocks), it loses in the two vertical dives, t10-25 (+1.6 ticks: it pitches down 3 ticks late and
//!   pulls back up mid-dive) and t85-100 (+1.8: it noses up first, dives 3 ticks late, stays vertical 4 longer),
//!   and comes out slower (0.2-0.3 b/t at the bottom). Its energy then stays about 0.05 b/t short to t190 (+2.5
//!   more, bled slowly), and level from there (no more lost). And from t10 to t155 the 527 never comes within the
//!   rejoin radius (0.5) of any library state (0.6-2.3): a faster way through a dive can't rejoin a slower
//!   flight within a segment, so segments can't find it. The library is one family: its 40 flights span 1.2 ticks.
//!   Why segments miss the first dive (`with527 branch 0,2 segdiag`): not the primitives, since with the 527 in
//!   the library, segments off the best flight at t2 or t6 rejoin it by t11-16 (304.9); without it, a flight
//!   diving as the 527 does has nothing to rejoin (it is faster than every library flight) and must live on in
//!   the beam, where at t18-26 the score ranks the 527's own states 1700th-2990th of 3000 (the kept read 300.3,
//!   the 527 304.9) and no kept state has a finishing descendant past t14.
//!   Stitching is cheap (rounds take 3 s with or without it); `stitch 16` stitches no more than 4, since few
//!   finishes are 0.5 blocks apart.
//! - Segments, second version (2026-12-08; from libA, 40 rounds each): a rejoin by position and heading (the
//!   flight no slower), forked so the flight goes on; real suffixes; the library up to 1000; branches weighted by
//!   value; polish smoothed (`price 10,3`, which alone takes libA's best 326.98 to 325.5); segments at the loose
//!   margin (a branch off a flight kept there had no child at the full one). Suffixes by `follow`: at first 5-15
//!   ticks behind even the flight they started on (scored by the least ticks to go within a block, which reads a
//!   state between flights as the best of them); scored by the nearest state by position and heading plus `fpen`
//!   4 a block, they match or beat it, but off the library they lose 3-8 (the library's controls no longer apply,
//!   and a wider beam, 1000, doesn't help): 320.20 in 244 s. Suffixes by `shift`: 319.70 in 174 s (the old
//!   segments: about 322.3 after 40 rounds, 321.1 in 174 s); of 91 kept suffixes, 19 landed 1-2 ticks ahead of the
//!   rejoined flight, 68 level. Branched before the first dive, rejoins carry no speed worth keeping (shift 0),
//!   and the best still loses 1.5 ticks there. Why (`rejointest`, segB): the 527's states at t16 and t20 do
//!   rejoin (flight 1, 0.4-0.5 blocks off, heading 3.5 degrees) but 0.1-0.25 b/t faster, and no shifted seam lands
//!   on that flight's state from there (-3 to +6 ticks); at t110 and t140 they rejoin and seam to 305.6 and 305.0
//!   (the 527 304.9). So the better dive is lost to the suffix, which must match speed exactly. Chained
//!   suffixes (`suffix chain`) that land on the rejoined flight's position (velocity free, or by heading too, in
//!   20- or 30-tick windows) don't keep it either: from the 527's t16 and t20 the windows land at most 0-2 ticks
//!   ahead and then on nothing, by the second dive (the flight's t106-109), even seeded with the 527's own
//!   controls; landing on position alone also turns the velocity, so later windows land behind (-1 to -3). A
//!   faster flight needs a line of its own through the second dive, which no library flight has.
//!   Searching that line again where a chain sticks (`suffix grow`, from the 527's t16, t20, t50 on segB): no
//!   flight. Chains that land behind (-1 to -3 a window) lose time all the way (1.02 b/t after 100 ticks), so a
//!   chain now stops there. Sub-beams then rejoin at the first chance (8-9 ticks in) where the chain sticks at
//!   once; held off 30 ticks, every rejoin they find is faster than the flight it rejoins, and its chain can't
//!   land a window without falling behind; with rejoins only at nearly equal speed (`smax 0.05`), a sub-beam
//!   must fly the second dive itself, and none finishes (0 in 300 ticks from the 527's t50, the second dive's
//!   start). So wherever a flight must find its own line through a dive, it meets the beam's old failure there.
//! - What the library keeps (2026-12-08, from libA, 40 rounds, seeds 1-5 on cif-cluster, `solver/jobs/seg.sh`; best
//!   after 40 rounds, mean and spread): old (`seam 30 kmin -3`, a flight kept if the library isn't full) 319.5,
//!   315.7-321.6; a 60-tick seam landing up to 15 ticks behind (`nocut`) 316.8, 313.6-319.7; `cut` (kept only if
//!   better than a flight it was made from, the one branched off or the one rejoined) 316.8, 313.7-318.6; `cut`
//!   and `evict` (it replaces the worse of those it beat, not the library's worst) 314.2, 311.6-315.6, and its
//!   library stays near 45 flights (80-140 otherwise). Both are the defaults since. A 30-tick seam can't shed a
//!   faster rejoin's speed at any shift (those seams fail instead). Flights seamed 4 or more ticks behind never
//!   beat their parent, and every new best landed 0 to 3 ticks ahead: the 60-tick seam's gain is not carried
//!   speed, and branching half the rounds just before a faster rejoin (`carry 0.5`) adds nothing (two seeds).
//!   One run takes 3-4 min on the laptop, 11-16 min on a cluster node; the same seed differs between machines.
//!   Branching where the library changed lately (`recent`, same setup): 0.5 314.6 (311.6-316.6), 0.8 318.6: no
//!   gain. 40 rounds from all five `cut evict` libraries at once (228 flights): 311.56 to 311.43, so their
//!   different gains don't combine by stitching.
//! - Why the best (`cut evict` seed 5, 311.56) still loses 6.6 ticks to the 527 (`splits`): it matches the 527
//!   through the first dive (t20, 0.1 behind), then loses 2.2 by t45 1.5-2.4 blocks off its line and up to 0.23
//!   b/t short; it keeps pace through the second dive (t80-140, 3.1 behind throughout); from t170 it cuts 2
//!   blocks inside the 527's line (1.7 ticks gained by t190), sheds 0.14 b/t at t190-200, and pays 4 ticks for it
//!   by t270. Segments off it there (`branch 0,165`, `segsteps`) can't find the 527's way: allowed to rejoin
//!   after 8 ticks they rejoin at once (t173); held to 40 they finish 8 ticks worse; held to 60 or 100, nothing
//!   rejoins. The segment beam's best kept reads up to 4 ticks better than the library (307.6 at t193) and then
//!   worse step by step (320 by t265, 331 by t317): the beam on its own loses 20 ticks over 150. The same at the
//!   first loss (off t10 or t14: 305.6 read at t38, 315.6 by t50). So the cost is not the departure's length but
//!   the beam's score over it: what it keeps reads better than it flies.
//!   That is, what it keeps reads better than its descendants do; whether the readings are wrong (`respawn
//!   189,8`, a full segment beam from each of the 8 best kept at t189, started with its own look and rates):
//!   six of them (reading 305.3-307.3) have no child that clears the walls a step on, and the other two (302.5,
//!   303.3) have children reading 311.4 and worse a step on, 322 two steps on, and no finish; the same at t193
//!   (307.6-313.7). The best-scored kept are dead ends: the score reads a flight about to hit a wall, or bound to
//!   lose 9 ticks in the next 4, as 4-9 ticks better than the library. Completing them by the nearest library
//!   flight's controls and a polish (`complete`) hits walls every time (they are 4-11 off any library flight,
//!   position plus 10 blocks a radian of heading).
//! - Why segments don't find the 527's way (`with527 hide527 branch 48,A seglen 60 minseg 60 segdiag`: a segment
//!   started on the 527's own state, the 527 kept out of tables and rejoins; cutev_s5's library, 2026-12-08):
//!   from its t166 the 527's next states read 307.4-308.7 throughout, but rank 1463rd-2998th of 3000 kept at
//!   t178-190 (the turn), where the kept read 300.2-306.6; the nearest kept is 2.5-3.2 blocks off it by t186, and
//!   from t194 on the 527 reads better than every kept flight, with none near it. From its t12 the same at the
//!   pull-out of the first dive: 2986th at t24, 1.3 blocks to the nearest kept, better than all from t36, and
//!   the beam ends with no finish. So the 527's way reads worse than flights that can't make the turn for 2-3
//!   steps, and the beam drops it there. Not for want of library flights near it: libraries do move toward the
//!   527 (`splits`; at its t190, libA's best 9.2 ticks behind and its nearest state 3.4 blocks off, cutev_s5 2.1
//!   and 0.05, cutev200_s5 0.0 and 0.05), but with cutev200_s5 the ranks at t182-190 and t24 are the same
//!   (2993-2999, 2986) and the beam keeps the same states: the table score reads only the fields' distance to go
//!   and the energy, not where across the course a flight is or which way it heads, so nearer flights only shift
//!   every reading together. Scoring by the nearest library state (`est near`) ranks it the same (2990-2998); at
//!   the first dive's pull-out no library state is near the 527's at all. There the library doesn't creep toward
//!   it either: cutev_s5's best is 2.3 ticks behind at the 527's t45 after 40 rounds and 2.1 after 200, though 32
//!   kept flights branched at t20-39. 85-95% of the suffixes tried fail as `no seam`, which counts both seams
//!   that can't land and, under `cut`, seams that couldn't beat the flights they were made from.
//!   Split (`seamprobe`, rounds off cutev200_s5's best at t8-t36): most can't land at any shift (+6 to -15), not
//!   for speed (rejoins there are 0.0-0.11 b/t faster) but because the seam runs into walls (-0.02 to -0.5
//!   blocks, one landing within 1e-11 of the state 0.1 blocks inside a wall); the rest land 1-4 behind and are
//!   cut. Solved at the library's margin (`seamloose`) about the same; a first guess pursuing the rejoined
//!   flight's states in 5- or 10-tick windows (`pursue`) turns some into cuts (t32: 14 can't land to 4) but not
//!   at t8. Rejoining within `rpos 0.12`: at t8 2 of 6 fail (16 of 16 at 0.5) and the round finds 307.61. Over
//!   whole runs (40 rounds from libA, 5 seeds, cluster; mean, sd): `rpos` 0.06 314.4 (2.2), 0.09 314.3 (1.9),
//!   0.12 313.0 (1.6), 0.18 311.5 (1.0), 0.25 315.2 (2.2), 0.35 314.0 (1.5), 0.5 314.8 (2.1): no trend past the
//!   noise but 0.18's; suffixes failing 45% at 0.06 up to 81% at 0.5.
//!   With the 527 in the library (its table, rejoins onto it), segments off the library's best at t12 and t166
//!   still don't take its way, and it ranks 2987th and 2996th of 3000 at t24 and t186: flights that can't make
//!   the turn read 298-301, the 527 its own 305.5.
//! - Scoring by the library near a flight (`est blur`, the probe on the 527's line, cutev200_s5): alone, the
//!   527 reads 309 at the turn (as the slower library flights near it) and the doomed flights still read
//!   299-306 (none near them, so the tables); with `bpen 5` on the tables' reading, at the turn the 527 ranks
//!   21st-1279th (2994th at t186 only), the nearest kept stays 0.8-1.6 blocks from it (2.5-4.5 before), and the
//!   segment rejoins at 307.5 (the library's best 308.57). At the first pull-out no library state is near the
//!   527's, so it reads as the tables plus `bpen` too (318-325, 2995th-2998th), with or without crediting speed
//!   (`bcredit 30`). Over whole runs (`est blur bpen 5 bcredit 30`, as above): 315.4 (314.4-317.6), against
//!   314.8 with the tables: no gain. With the 527 in the library (not hidden), off the library's best at t12 and
//!   t166, `near` and `blur` rank its states 2986th-2997th at t24 and t186 as the tables do: they read it right
//!   (305.5) but read the flights with no library state near by the tables. `est knn` reads every flight by its
//!   16 nearest library states (however far), as a soft least of each one's ticks to go plus 2 a unit of the
//!   metric to it (a mean read the 527's own state at t28 46 ticks late, 14 of the 16 nearest being near copies
//!   of slow flights): with the 527 in, it ranks first at every step but t24; hidden, from its t166 it ranks
//!   9th-836th, the beam stays 0.5-1.5 blocks from it and its lineages reach 305.4 (313.0 with the tables); from
//!   its t12 still 2868th-3000th at t24-36 (no library state near). Over whole runs: 316.4 (sd 1.6), 90% of
//!   suffixes failing, rounds 1.5 times as long: worse than the tables (314.8). A fifth of its rejoins (kept or
//!   failed) are onto the flight the round branched off, by index, as with the tables; nearly all failures find no
//!   seam before the cut, four in five of those into a wall (negative clearance).
//! - How diverse the libraries are (as of 6f5b78d; flights' crossings near the 527's state, grouped greedily at
//!   0.5 in the knn metric): libA is one line; after 40 rounds 4-18 lines a cross-section, after 200 rounds 3-35,
//!   fewest near the start and the finish, most at the t185 turn; `est knn` libraries fewer (1-17). But the lines
//!   are on slow flights: the median flight is 5-12 ticks behind the best, the flights within a tick of it (1-8)
//!   lie on 1-2 lines at t30 and 1-5 at t185, and half the rounds branch off a flight within 0.1 tick of the best
//!   (90% within 2). The 527's line is 0.4-1.9 in the metric from every library at t16-50, the nearest state there
//!   0.1-0.9 blocks off, 0.03-0.10 b/t slower, 1-5 degrees off in heading and a tick or two later: no library
//!   flies the pull-out as fast. At the t180-192 turn it is 0.1-1.5 off, varying by seed.
//! - Less skewed branching, and `spread` (2026-12-09, bfa261f, 40 rounds from libA, 10 seeds, cluster; mean and
//!   standard error): base 314.6 (0.8); `temp 3` 316.0 (0.6), a round off a flight within a tick of the best a third
//!   of the time against three quarters, the library 27 lines at t185 against 17; `temp 6` (5 seeds) 318.2;
//!   `spread 30` 313.1 (0.5); `spread 60` 314.3 (0.5); `spread 30 temp 3` 316.6 (0.8). Rounds spent on slower
//!   flights diversify the library but cost the best; `spread 30` may help a little and adds no lines near the
//!   best. None brings the library nearer the 527 (pull-out 1.26 to 1.1 in the metric, turn 1.23 to 1.0-1.3).
//! - Can a segment beam fly the 527's pull-out at all (2026-12-09, `segdiag`, a 60-tick segment off the 527 at
//!   t2, `hide527`, no rejoins)? With the tables, from libA, width 3000 or 30000, `spread 60`, `pextra` near the
//!   pole or `afloor`: the nearest kept is 0.3 in the metric at t14 and 1.9-2.3 at t18, and never back. Scored by
//!   the 527 alone (`lib only527 est knn bk 1 bpd 20`), so only following it counts: hold 4 the same (2.1 at t18,
//!   lost by t22); hold 2 0.7-1.0 from t18; hold 1 0.5-0.8; hold 1 `afloor 0.1` 0.35-0.45 through t35. The 527
//!   brakes there: at t16-17, pitch 89.8-90, it turns yaw 128 degrees from its heading (-37 then -91 a tick), and
//!   the lift's pull toward the look sheds a sixth of its horizontal speed a tick (1.32 to 1.10 to 0.96 b/t at
//!   t17-19) while its heading moves 6 degrees a tick; then yaw comes back 15-20 a tick. A 4-tick hold of one rate
//!   can't make that sequence, and with `arc` the yaw rates near 90 are tens of degrees apart. (Its controls:
//!   lead off the heading -36 at t16, -126, -106, -86, -68, -53 to -11 at t31, pitch 89.97 at t17-20 easing to 84 by
//!   t31; each tick a tenth of the velocity turns toward the look, so a look 126 degrees off keeps 0.845 of the
//!   horizontal speed.) With `prims look` (held lead and pitch) and `pextra` to 89.95, following only the 527:
//!   hold 4 loses it at t18 as every set does; hold 2 0.4-1.0 from t18 (0.35-0.5 with steps starting at odd
//!   ticks, so t17-18 is one); hold 1 0.4-0.5. So the brake needs holds of 1-2 ticks, whatever the primitives.
//!   With `prims look hold 2` and the tables (from libA, `hide527`, steps at odd ticks) the beam is 0.3-0.8 off at
//!   t13-17, then the 527 ranks 2997th-3000th of 3000 at t19-29 (the tables read it 4 ticks behind the best kept)
//!   and is gone; by t33 it ranks first. Over whole runs (40 rounds from libA, 5 seeds, cluster): `prims look`
//!   hold 4 315.2 (sd 3.6), hold 2 313.5 (1.1, rounds 2.8 times as long); `fine arc` hold 2 316.0 (3.6); against
//!   314.8; no library nearer the 527 (1.1-1.2 at the pull-out).
//! - Path segments (2026-12-09, `seg paths N`, 40 rounds from libA, 10 seeds, cluster, commit 29abb10): `paths 16`
//!   313.54 (standard error 0.55), `paths 16 vcell 0.25` 313.96 (0.68), `paths 32` 314.78 (0.87); the beam's
//!   segments 314.65 (0.81). As good as the beam, no better; 450-670 s a run. Pursuit alone flew 0-60 ticks behind
//!   the flight it aimed at; the seam from the branch lands at shifts of +5 or less, and the paths' spread (a few
//!   blocks) mostly collapses onto the library's line in pursuit.
//! - Chords (2026-12-10, `seg relax xz|xyz`, same setup, commit be68cd1): libA polished under chords starts at 324.46
//!   (`xz`) or 324.05 (`xyz`), 11 of its 27 flights dropped; after 40 rounds `paths 16` 313.87 (0.60) under `xz`,
//!   315.19 (0.46) under `xyz`, the beam's segments 314.51 (0.42) under `xz`. Path seams land at a mean shift of
//!   +0.11 (`xz`) and +0.42 (`xyz`), against -0.04 under the L. So corners pinning the suffix don't limit the
//!   seams much here: see docs/tasing-tips/corner-lock-in.md.
//! - Gate seams (2026-12-10, `seg paths 16 pjoin gate`, same setup, commit 482d163): 320.06 (0.40) after 40 rounds,
//!   `gwin 6` 321.00 (0.49), `gstep 15` 326.92 (nothing kept in 9 of 10 runs); against 313.54 for the Reach seams.
//!   Over 8 rounds it led (320.48 against 321.52), then stalled: most rounds of a run kept nothing. Of 1170 failed
//!   solves (10 runs), 636 cleared the walls at the margin and still missed the gate's crossing, 534 hit. The seams
//!   that landed crossed their first gate at -3 to +2 ticks against the flight aimed at. Why (12 rounds dumped,
//!   `pathdump`): crossings sat on the window's bound (92 of 125 kept stretches, mostly its floor: a plane with no
//!   value on the state dives), and solves pressed against the margin, ending at 0.0071-0.0080 of 0.008; accepted at
//!   the library's margin since, 8 rounds reach 321.71.
//! - Gate value tables from the library (2026-12-10, `pjoin gate gtable gval score|knn`, 8 rounds, one seed): `knn`
//!   324.77, `score` 326.98 (nothing kept). `knn`'s table is a bowl, +2 to +6 ticks a node off the family's center
//!   whichever way, faster too, so it pins every crossing to the family (shifts -3 to +2); `score`'s is about linear
//!   (higher and faster read better, 1.5-2.6 ticks a node) but can't read half its cells on some gates (filled 5 ticks
//!   worse than its worst), so it is a plane with cliffs.
//! - Gate value tables by real solves (2026-12-10, `seg paths 16 tables`, 10 seeds, 40 rounds, cluster), against
//!   313.54 for the Reach seams: nodes about the family's mean (f902946) 315.97 (0.71) with gates every 20 ticks,
//!   315.11 (0.75) every 10; about the best flight's own crossing (520b43c) 315.35 and 313.76; cells completed for
//!   real to the finish (2ff6ce8, `rtk 3`) 317.75, 8600 s a run. On rt10_s1's final library (best 311.64) the
//!   real-completion tables read the best flight within 0.1 of its own time from the sixth gate on, but 1.2 off at
//!   gates 1-4 and 9.5 at the first: completions from one cell range 304.9-380 (`rtdebug`), so the early cells carry
//!   the noise of five chained solves.
//! - Pooled libraries (2026-12-10, 40 rounds, 5 seeds, cluster): from 12 runs' libraries pooled (560 flights,
//!   best 310.05), the beam reaches 308.15 mean (307.26-308.71), `paths 16` 307.45 (307.05-308.05; 400 s a run),
//!   `paths 16 tables` 309.69. But the pool isn't why: 40 more rounds from rtc20_s6's library alone (310.05) reach
//!   307.54 mean (307.05-308.05), as the pool did; from p16k_s3's alone (310.33) 309.18-310.18. The pooled 307.05
//!   (g2p_s1) is p16k_s3's start (to 0.01 blocks, t2-35), a new middle, and rtc20_s6's best from t98 on, 3 ticks
//!   early (`stitch`): its start and middle onto p16k_s3's own finishes 308.18-308.33 (onto rtc20_s6's best,
//!   307.05 again); rtc20_s6's starts seam onto its middle once in 160 tries (308.05), p16k_s3's at every cut
//!   (307.05). Drawn as lag at the same place (`runs/beam/stitch_ablation.png`): the "new middle" is p16k_s3's own,
//!   within 0.25 ticks and 0.6 blocks, bent onto rtc20_s6's line; p16k_s3 loses 3.3 ticks after t100 and rtc20_s6
//!   its 3 before t98 (1 at the t15 dive, 2 at t75-95, each a speed dip). So it is a true cross of two parts that
//!   each existed in one library, not a middle the pool found. But the join isn't a short seam: p16k_s3's 10 best
//!   cut at t80-130 onto rtc20_s6's 10 best (Reach seams of 5-20 ticks) reach 309.05 at best, and its 310.33
//!   never lands on rtc20_s6's 310.05; the 307.05 re-flies t43-98 to join them. `seg paths 16` rounds (10, 2 seeds,
//!   laptop) from the two pooled reach 309.05 with branches anywhere, against 309.33-310.05 from rtc20_s6's alone and
//!   310.18-310.33 from p16k_s3's; with branches at t35-50 (`bwin 35,50`) 307.05 by round 3 and 308.05 (a round
//!   off p16k_s3's 310.33 at t35 onto rtc20_s6's line gave the 307.05 again), against 308.05-309.05 and
//!   310.18-310.33 alone. So the cross needs both libraries and a round branched before the middle.
//! - Predicting crosses (2026-12-10, `tools/cross_plan.py`): A's best to tick x, then B's best from its nearest
//!   point, over x where they're within a block; the known pair reads 307.10 (got 307.05). Of 182 ordered pairs of
//!   the 14 first libraries, rtc20_s5 to t96 then rtc20_s6 reads 306.76: 10 pooled rounds (2 seeds) 307.05 (a true
//!   cross: rtc20_s5 to 0.06 blocks through t60, rtc20_s6 exactly from t96) and 310.05 with branches anywhere,
//!   308.05 and 309.05 at t35-50, about rtc20_s6 alone (308.05-309.05). rtc20_s5 then rt20_s6 reads 307.01 and
//!   gives 309.27-310.23, as rt20_s6 alone (309.28-310.28): at the crossover rtc20_s5 is 0.18 b/t faster and
//!   10.7 degrees off rt20_s6's heading, where the known pair is 0.12 and 6.2. The prediction is an upper bound;
//!   the short seams (`stitch`) get 309.05, 308.05 and 310.22 of the three. Joinability is the missing term.
//! - The seed beam (2026-12-10, laptop, `keep 16`, the few kept finishes polished): deterministic at every seed,
//!   so `snoise 2` (score noise, seeded). Width 3000 331.36 median of 10 (325.83-332.79, 18.5 s each), 1000 340.09
//!   of 30 (7.2 s), 300 357.16 of 100 (3.4 s), 30 no finish. At one wide beam's time, best of 3 at 1000 is 335.81
//!   and of 5 at 300 352.09: the wide beam wins. Polishing the best 200 finishes instead of the few kept moves 300's
//!   358.26 to 357.78 and 100's 414.90 to 411.42: narrow beams fly bad lines, not rough ones. Its table read from a
//!   raw human recording (`refrun`) instead of the 527: Luna's 31.58 (379.0 ticks from the start) 330.41, lqmbda's
//!   34.02 (409.5) 333.99, a 42.54 (494.0) 331.83, against 330.80 with the 527's (304.9): any complete run sets the
//!   pace well enough; with none (`est free`) 357.
//! - Libraries from scratch (2026-12-10, `jobs/lib.sh`: the seed beam, then 60 `seg paths P` rounds, 5 seeds, the
//!   seed beam the same for every seed; cluster): best after 60 rounds, mean (time a run) -- width 3000: `paths 16`
//!   311.94 (684 s), 8 314.68 (412 s), 4 317.56 (302 s); 300: 315.25, 317.55, 319.88; 100: 315.17, 319.07, 320.33.
//!   A round costs 11.4, 6.9 and 5.0 s at 16, 8 and 4 paths; at matched time 8 paths is about as good as 16 (60
//!   rounds of 8 314.68, 30 of 16 315.77). Where the rounds move the library (`ckpt 5`; the best 5 flights' states
//!   to the next checkpoint's nearest, 12-block cells; width 3000, 16 paths): 0.51 blocks a state r5-10, 0.26
//!   r10-15, 0.03-0.11 after; from r20 on almost nothing at the start (t0-45, under 0.05) or the end (t240 on,
//!   0.00-0.05), still 0.1-0.3 at t50-100 and t160-200. Ticks lost to the 307.05 at r60 (each run's best,
//!   `tools/library_movement.py`): typical losses sit in the same cells (t227-241, t258, t274, t131; per-cell loss
//!   correlates 0.41-0.54 across seeds), but the least loss per cell over the 15 runs (3 configs) sums to 0.42
//!   ticks, against 5.46 for the median and 4.0-9.8 for the runs themselves: in no cell does every run lose 0.3+.
//!   So some run has nearly every stretch; joining them is the question.
//!   Diversity (mean distance from each state of one best flight to the other's nearest point, both ways): seed
//!   beams with `snoise 2` differ by about as much at every width (1.04 blocks between beams at 3000, 0.95 at
//!   1000, 1.08 at 300; within a beam its kept flights 0.37-0.47 from its best), so narrow beams don't buy it. After
//!   the rounds, from one seed beam per width, seeds' best flights are 0.73-0.82 apart at r20 and 0.56-0.59 at r60
//!   from width 3000, 1.07-1.24 and 0.63-0.83 from 300 and 100: rounds pull seeds together, and a worse start
//!   leaves them further apart.
//! - Library size and seed variety (2026-12-10, width 3000, `paths 8`, 60 rounds, 5 seeds, cluster; mean best,
//!   seeds' best flights apart, ticks lost to the 307.05 per 12-block cell: the median run's total, the least per
//!   cell over the 5 summed, and the per-cell loss's correlation across seeds): one seed beam for all seeds 314.69,
//!   0.59 blocks, 8.1, 1.28, 0.47; seed beams differing by seed (`snoise 2`) 314.08, 0.57, 6.4, 3.38, 0.64; one
//!   noisy beam keeping 64 at 0.3 blocks apart (starting 13-65 flights, ending 43-84) 314.88, 0.77, 7.2, 0.61,
//!   0.28; four noisy beams pooled 316.63, 0.72, 10.3, 3.36, 0.51; `libmax 10` 315.65, 0.58, 8.1, 3.06, 0.54
//!   (`libmax 20` never binds: the same runs as no cap). So a bigger start costs a little per library and is the
//!   most varied across seeds; seed beams that differ don't make the seeds' losses less alike. 5 seeds each: the
//!   per-cell sums are noisy.
//!   Distances between flights (as above, mean both ways), within a library's top K (64, 16, 8, 4) and across
//!   libraries' top K (64 ... 1): one initial beam for all runs 0.91, 0.75, 0.56, 0.56 | 1.11, 1.05, 0.95, 0.98,
//!   0.98, 0.89; initial-beam noise 2: 0.98, 0.76, 0.65, 0.65 | 1.16, 0.95, 0.88, 0.89, 0.90, 0.92; initial library
//!   64: 0.97, 0.66, 0.59, 0.48 | 1.38, 1.10, 1.05, 1.01, 1.01, 1.01; `libmax 10` 0.65 ... | 1.01 ... 0.98.
//!   Joining them (each config's 5 libraries pooled, 20 `paths 8` rounds, 3 runs; from the pool's best): initial
//!   library 64 313.54 to 311.65-312.67; noise 2 313.47 to 310.51-312.57; one initial beam 311.71 to
//!   310.71-311.65; four beams pooled 314.54 to 313.54-314.54; 16 paths (684 s a library, against about 400)
//!   310.64 to 308.65-310.26. Pooling gains 0.3-2 ticks over the pool's best; no config's variety stands out yet.
//!   Initial-beam noise (initial library 64, 5 runs; mean best, runs' best flights apart, across-library distance
//!   at top 1): 0.5 314.97, 0.70, 0.97; 1 315.51, 0.87, 1.14; 2 314.88, 0.77, 1.01; 4 316.87, 0.73, 1.00; an initial
//!   library of 256 315.02, 0.64, 0.90. Libraries held at one size (`libtop L libmax L`, the initial beam keeping 256
//!   at 0.1 apart, noise 2): L 16 315.84 (311.64-320.53), within top 4 0.69, across top 1 0.91; L 64 315.67
//!   (313.72-318.69), 0.57, 1.02. Pooled with each library's top K (20 `paths 8` rounds, 3 runs): L 16 from the
//!   pool's best 311.64 to 310.64-311.64 at every K (1 to 16); L 64 from 313.72: top 1 311.65-312.72, 2
//!   311.66-312.72, 4 310.64-313.65, 8 311.65-312.64, 16 312.65-313.72, 64 312.65-313.72. Gains come in whole ticks
//!   (a join onto a suffix a tick ahead), a few flights a library do as well as all of them, and no pool reaches
//!   what its stretches add up to (within half a tick of the 307.05): the joins, not the variety, are short.
//! - Crossing rounds (2026-12-11, `xaim`, commit 9c51340): on p16k_s3 and rtc20_s6 pooled it picks their pair and
//!   crossover itself (t92-97, +3 predicted) and finds the 307.05 in round 1 and 8 of 10 (2 runs; random rounds
//!   309.05). On the fixed-size pools (20 `paths 8` rounds, 3 runs, same as the random rounds above): L 16 top 1
//!   308.68-311.64, top 4 310.65-311.64, top 16 307.65-310.65 (random 310.64-311.64 at every K); L 64 every round
//!   aimed top 1 311.65-311.74, top 4 311.65-311.66, top 16 and 64 310.71-310.76 (random 310.64-313.72, mostly
//!   312.6-313.7); half the rounds aimed about the same (310.65-311.73). About 1-2 ticks over random rounds, but
//!   pairs predicted +2.4 to +3.9 mostly land a tick: the join still loses most of the predicted lead.
//!   By branch window on three pairs of the L 64 top-4 pool (`xpair`, 6 rounds a window; `tools/xwin_plot.py`,
//!   `runs/beam/xwin_sweep.png`): 12->2 (predicted 310.65) gives 312.65 branched 90-50 ticks before the crossover,
//!   311.65 at 50-10; 14->6 (312.51) 313.56-314.57; 13->1 (312.24) 312.64-313.65. Drawn as lag behind A, the new
//!   flights follow A, take a tick or two behind it at the crossover (where B's own lag peaks), then gain what B
//!   gains after: each join costs about a tick at the crossover, at every window. (The lags looked like whole-tick steps; that was
//!   the lag's projection clamped to the segment ahead of the nearest state. Measured either side, 7-9% of the
//!   lags are whole ticks. Nor do they share stretches at a fractional lag: on five pool pairs, 1-4% of ticks lie
//!   within 0.05 blocks and 0.01 b/t of the other flight, the longest stretch 13 ticks, median 0.4-0.7 blocks
//!   apart, 2026-12-11.)
//! - Wide turns (2026-12-11, `tools/wide_turn_plot.py`, `runs/beam/wide_turn_t238*.png`): against the 527, the
//!   305.68 (g4p_s1) loses 0.8 ticks at t238-262 (the 527 0.1-0.45 blocks outside the turn, 0.5-0.9 higher, up to
//!   0.16 b/t faster), 0.8 at t382-406 (0.4 outside) and 0.7 at t505-523. At t238-262, 6 rounds of 16 voxel paths
//!   spread +-3 blocks both ways and none of 576 pursuits keeps within 0.35 of the 527's line: not tight, too
//!   coarse. Handed the 527's own line as the path (`pref527`), most pursuits still overshoot 1-3 blocks, but round
//!   4 found 304.68 (0.26 under the 527): the 527's line through t238-262, within 0.1-0.2 blocks and its speed, then
//!   the 305.68's. A diagnostic only (the 527 is human-derived): the sampler never proposes a line this close.
//!   How it was found: pursuits only seed seams (`pjoin seam`), a Reach solve from the branch onto the aimed
//!   flight's exact state, the pursuit's controls the guess. Seeds reading 304.7 came every round, landing just past
//!   the turn (ticks 38-44, seams of about 25 ticks), and their seams landed a tick late (305.7) or not at all; the
//!   304.68 came from a seed reading 305.7 whose seam ran to tick 73 (about 55 ticks) and landed a tick early. First
//!   round reaching it (3 runs of 8): aims 20-80 ticks on, rounds 4, 1, 2; aims 45-80, rounds 1, 0, 2 (seams then
//!   land 2-3 ticks early). Why pursuits overshoot: each tick holds each control `pahead` (6-16) ticks and scores
//!   only the end, progress along the path less `pcross` (0.3-1) a block off it. With `pahead 2,4,6 pcross 3,10`,
//!   55 of 576 keep within 0.35 of the line, but 0.2-0.4 b/t slower: tracking the place costs the speed, which only
//!   the seam's solve recovers.
//!   What changed (`tools/pair_controls_plot.py`, `runs/beam/pair_304_305.png`): at the same place the 304.68 holds a
//!   straight 90-degree dive to tick 32 and pulls out hard where the 305.68 eases out from tick 20; 1.99 b/t at the
//!   bottom against 1.87, up to 1.15 blocks wide (over half a tick of distance); 0.2 ticks gained at 17-20, 0.6 at
//!   the pull-out (33-42). Found without the 527 (`pbump`, 8 rounds of 16 from the 305.68 alone, aims 45-80): the
//!   same flight (within 0.22-0.33 blocks) first in rounds 1, 0, 6 of 3 runs; with the bump near zero (`bamp
//!   0.001,0.002`) rounds 4, 0 and none. The bump is not what finds it: a guess along the flight's own line and a
//!   seam of 45-80 ticks is, the solve finding the later pull-out itself. `stitch` of the flight onto itself (cuts
//!   8-20, seams 25-70 ticks, its own controls the guess) lands only at no shift.
//! - Own-line rounds (2026-12-12, `pbump bamp 0.001,0.002 plo 45 phi 80`: paths along the aimed flight's own line,
//!   seams 45-80 ticks): from the 304.68, 30 rounds of 16 (5 runs each) reach 304.46-304.52 branched at ticks
//!   140-170, 304.50-304.68 anywhere; nothing branched at 268-285 (the aims run past the end). The 304.46 flies
//!   with port and verifies, timed 527 (`flyout`): the timer counts whole ticks, so a 526 needs under about 304.0.
//!   From scratch, the same initial libraries as the fixed-size ones above, 60 rounds of `paths 8`: L 16
//!   307.66-312.70 (mean 310.23; voxel paths 315.84), L 64 308.54-314.81 (311.01; voxel 315.67), in 241-339 s
//!   (voxel 296-512).
//!   A second generation from the 304.46 (15 runs of 30 rounds) gains nothing. Against the 527 it is level through
//!   t460, 0.83 ahead at t496-505, and gives back 0.46 by t523, where the 527 runs 0.6 lower. Rounds there need
//!   `seam 5 kmax 0 bwid 2,3 pjoin dir` (the aim's cap is the flight's length less `seam`, `kmax` and 10; a bump
//!   wants its width and 6 ticks): hundreds of finishes, best 304.49; along the 527's line (`pref527`) 304.51.
//!   Crossing on the own-line pools (top 4, 20 rounds of 8, 3 runs): random own-line rounds L 16 307.66 to 306.66,
//!   307.66, 306.66; L 64 308.54 to 307.50-307.72; aimed (`xaim 1`) nothing (307.66; 308.50-308.54): its pairs read
//!   +2-3.7, its seeds 2-5 ticks worse than either flight, B's line followed from A's branch 20-60 ticks early.
//!   60 random own-line rounds on the L 16 own-line pool (5 runs, 240-354 s): top 4 306.65-306.66, top 16
//!   306.65-307.65; most of it by round 10-40, then flat. The pooled third generation
//!   (80 rounds; 305.68, 306.57 mean) is 0.07-0.2 blocks off every second-generation flight: refined, not crossed.
//! - The recipe from the 527's own states (2026-12-10, `jobs/from.sh`: `keep 16` then 40 `seg` rounds from the
//!   527's state at tick T, no other library, 3 seeds, cluster): best of 3 against the 527 from there, T 222
//!   +9.6, 237 +9.7, 252 +10.6, 268 +4.6, 297 +7.7, 333 +1.3, 369 +2.6, 407 -0.5, 440 +1.2, 476 +0.3, 500 0.0.
//!   Seeds spread 1-3 ticks, so differences of neighbors are noise below about 3; the steps above it are at
//!   t252-268, t297-333 and t369-407, the turns where the library loses speed or height against the 527.
//! - Why the old pipeline reached 304-305 and this doesn't (2026-12-10; ticks from t222, `tools/beam_stretches.py`
//!   at the routes gates): human runs polished, best 311.2; routes stitched 353-385, routes polished 317.5-320.9;
//!   human stretches spliced (`pass4`) 308.2; `cross_34` (the 535) 304.26; the 527 304.94. So the routes never
//!   reached 305 alone: the gain came from splicing close relatives of one human-derived flight, which meet the
//!   gates in nearly the same states. Our best flights follow the 527's route within 0.5-1.8 blocks, 2-3% slower
//!   on every stretch (7 ticks by the finish). The best of each stretch across 240-637 of our flights sums to
//!   305.1-305.8, but they don't join: Reach seams onto each other (`xcross`) give 310.7-313.5, and `optimize
//!   --hybrid` fails 23 of 24 splices at the t505 seam (the 24th polishes worse). On one flight `optimize` changes
//!   nothing (rt10_s1, 534.49 whole-course): our flights are its local optima too. Our flights miss the server's
//!   tick-behind legs by 0.05 (`libcheck`).
//! - Does keeping no-better flights pay later (2026-12-08, `nocut`, 120 rounds, 5 seeds, cluster): 44-114 kept
//!   a round no better than the flights they were made from; 9-13 a run had a child better than that (all but
//!   two one generation on), 0-7 of them a new best. Still worse overall: 312.8 mean after 120 rounds, against
//!   310.3 for `cut evict` (which reaches 308.1-310.6 by 180-200 rounds).
//! - Memory: one run's peak footprint is 5.7 GB (`/usr/bin/time -l`; resident size misses compressed pages). Four at once crashed a 16 GB laptop twice (watchdog reset, 2026-12-08).
//!   Run one at a time, with `RAYON_NUM_THREADS` below the core count.
//!
//! As of 2026-12-07 (commit after 4606c42), from the 527's door state, margin 0.008, no server legs (as `door`), the
//! 527's own controls polished the same way reading 115.93:
//! - Scored by free distance at a cruising speed, the beam takes the shortest way, slit C/D (x about -12), and
//!   dives early: best 149 ticks, 141 polished. Scored by energy (`energy`, `eff` 0.54 fits the 527's distance
//!   to its ticks left at t0, t80 and t100 alike), 134 and 127.
//! - The 527's own states score better than anything the beam keeps at every step, so the score isn't what
//!   loses its route: the beam never threads slit A (x -43, a block wide), the long way round. Its nearest kept
//!   state drifts from the 527's past 2 blocks by t40-60 at every width, hold and primitive set tried.
//! - Held to one opening (`through`), slit A finds 117.6 and polishes to 115.37-115.70 (12 of 16 flights) with
//!   side basins at 116.3, 116.9 and 118; slit B 116.7-117.1; the doorway 140.9, C 134.5, D 137.9, as `door`
//!   found (20+ ticks slower). About 6 s a beam (`prims fine`, width 3000, hold 4) and 4 s a field.
//! - The beam's value ranks flights loosely (its 13th polishes best), and the polish keeps the primitives'
//!   steps in pitch: DDP moves controls that barely matter only a little (docs/tasing-tips/controls-that-barely-matter.md).
//! - Open (no `through`), diversified by class (`history`, `ahead`; 2026-12-07), slit A still dies: best polished
//!   131.9 by history, 135.7-138.5 ahead 30 or both, against 131.9 with neither, and the nearest kept state is 12
//!   blocks off the 527's by t40, sooner than with neither. Compared by conflicting sides, 1-6 classes a step are
//!   within the reserve's slack by history (hashed as sets, thousands, up to 125k among a step's children), 6-114
//!   ahead, which are mostly which block of the north wall a coast would hit. Before the wall a flight is in open
//!   air, so neither descriptor tells an A-bound flight from a C-bound one; what kept A alive under `through` was a
//!   score that wants A, so its flights line up.
//! - Alternative routes by the penalty method (`routes`; 2026-12-07): with `radius 8 by 2` the first five cross
//!   the north wall at slit D, the doorway, C, B and A, no plane picked; at radius 1.5 or 5 they stack up and down
//!   one tall slit. Turning a route into a beam's score is the hard part. Each route's own penalized field
//!   (`route K`): 131.9, 121.5, 117.3 (C, against 134 held to C by `through`), 119.6, and no finish through A,
//!   since the penalties of earlier routes also bend the shared way downstream. A 3-block corridor round each
//!   route: 123.4 at best. A waypoint at the route's pinch (`waypoint K`): 117.0 through A's route, though its
//!   waypoint landed past the wall, not at the slit (grid paths hug walls, so the nearest a wall is a corner
//!   anywhere); by least free space (`byfree`), worse, at the hall's entry where the penalties bent the routes.
//!   So: unpicked, 117.0-117.3, against 115.37 held to slit A by hand and 115.93 for the 527.
//! - So routes are picked by hand, as waypoints (`via`): which slit is something to see by eye, and the beam is
//!   for flying a route well and for synthetic data, not for finding routes. Via slit A's middle
//!   (`via -43 190 100.5`) polishes to 114.77-115.14, via B's (`-38 190 100.5`) 115.07-115.29, via C's (`-15 194
//!   100.5`) 139.5: better than `through` (115.37, 116.7), since past the waypoint the score is the free field.
//!
//! - Taut routes (`taut`, 2026-12-07; defaults: 64 samples, sigma 1, scale 6, margin 0.05, width 2): 51 routes in
//!   about 65 s, through every opening of the north wall: D (opening 11) 10 of them, shortest 202.1 blocks; C (10)
//!   14, 202.6; the doorway (8) 12, 203.7; B (5) 10, 209.6; A (4) 5, 210.6. Pulling taut has converged (pulled
//!   again, even with 5 times the rounds, they move under 0.1 and stay the same route), so the 51 are real minima:
//!   choices multiply, one per window, per side of a structure in the shaft, per side of a lantern. Length doesn't
//!   rank flights: A is the slowest to walk and the fastest to fly (114.77 above).
//! - Following a taut route (`taut K follow M`, routes of e424792's run, `energy prims fine polish 12`; best
//!   polished): through A, corners 116.34 (the beam nearly dies: 419 finishes), corridor 115.39, needed (4
//!   waypoints) 115.06; B 115.66, 116.10, 115.67; D 141.5, 136.7, 142.8; the doorway 130.9, 129.2, 130.8 (against
//!   140.9 by `through`). None beats one hand waypoint at the window (A 114.77, B 115.07), and through D all lose
//!   to the open beam (127): a route helps only at its choices, and its corners also pin a height the flight
//!   would rather pick.
//! - Smooth controls (`tau`, 2026-12-07, `energy via -43 190 100.5 polish 12`; best polished, then the polished
//!   pitch's summed |change| a tick from the door to g2, the 527's 230): `prims fine` (steps) 114.77, 649;
//!   `prims smooth tau 1` 114.81, 547; `tau 2` 116.87, 433; with `snap`, 114.94 and 115.47, no smoother. The
//!   polish keeps a smooth beam's shape (the steps were the primitives', not DDP's), except that it snaps the
//!   pull-up to 90 (pitch 0 to 90 in one or two ticks, where the 527 takes 8) whatever the beam did, and `tau 2`'s
//!   beam takes 12, probably where its two ticks go. Unlike the 527, which cruises at 15-20 with slow waves, every flight here
//!   holds level and pitches up in humps of 20-70.
//! - Charged for roughness (`rough`, as `etas::search::Opts::rough`; `prims smooth`, same waypoint; best polished,
//!   then the polished flight's roughness to t90, the 527's 60): steps 114.87, 980; steps `rough 0.005` 116.28,
//!   172; `0.01` 115.82, 248; ramps (`ramp`) 115.58, 290; `ramp rough 0.002` 114.84, 303; `0.005` 115.08, 452;
//!   `0.01` 115.35, 158; `tau 1 rough 0.005` 115.87, 240. Small changes to the beam move its best by 0.5, so
//!   only the steps' 1.0-1.4 lost to the charge stands out: it holds pitch for 30 ticks, and puts off the
//!   pull-up to 90, the biggest change of all, which the polish then makes in a tick or two at t88-90 whatever
//!   the beam did. `ramp rough 0.002` cruises nearest the 527's shape, a wave about 15.
//! - With relative primitives too (`rel`, 2026-12-08; same; best polished, roughness to t90, steps of 30 the best
//!   flight took relative): steps 115.42, 697, 6; `rough 0.002` 115.77, 321, 11; `0.005` 115.50, 228, 11; `0.01`
//!   115.59, 163, 14; ramps 116.03, 623, 3; `0.002` 116.83, 343, 5; `0.005` 114.78, 264, 5; `0.01` 115.89, 325, 4;
//!   relative alone (`prims none rel`) 116.72 and, `rough 0.002`, 116.37. The charge does pick relative steps over
//!   absolute steps (6 of 30 to 14 as it grows), seldom over ramps, whose own changes are already gradual. Steps
//!   with `rough 0.01` cruise the most like the 527 (smooth, 10-30). In every run the beam dives (pitch to 89)
//!   at t92-100 and the polish moves it to t88-90, where the 527 dives over t84-92: the beam's dive is late, and that is
//!   probably where it loses most against the polish.
//! - Noise (2026-12-08): each setting at widths 3000 and 2500, with the waypoint as above and moved 0.3 each way
//!   in x and y; best feasible polished, best and median of the 10, roughness median: steps (`fine`) 114.70,
//!   114.70, 936; `ramp rough 0.002` 114.81, 114.84, 309; `rel ramp rough 0.005` 114.78, 114.78, 264; `rel rough
//!   0.01` 115.53, 115.59, 163; `tau 1` 114.81, 115.08, 489. Most runs of a setting find the same flight; the
//!   spread is a few bad ones (the waypoint moved -0.3 in x or y, for the ramps). So the smooth seeds cost about
//!   0.1 at the median, and the heavier charge 0.9.
//! - Polished with rotation priced (`price`, as the 527 was finished at 0.3; same 10 runs): the price makes
//!   flights faster as well as smoother. Steps, price 1: 114.59, 114.72, roughness 481; 3: 114.60, 114.90, 360.
//!   `rel ramp rough 0.005`, price 1: 114.56, 114.68, 136; 3: 114.57, 114.60, 69, against the 527's 60, and its
//!   pitch a slow wave with a dive over 6 ticks from t85, as the 527's. A rough seed polishes only partly
//!   smooth, so the beam's charge still pays. More priced polishes fail the loose margin (35 of 120 at price 3
//!   from the ramps, against 11 unpriced). The 527's own controls, so polished: 115.93 unpriced, 115.33 at 0.3,
//!   115.92 at 1 and 3.
//! - Waypoint placement (2026-12-08; `rel ramp rough 0.005`, waypoint moved 0, 0.3 and 1 each way in x and y,
//!   unpriced): aimed at its middle (the default), 114.81 at four placements, 115.7-117.8 at the others, and no
//!   finish 1 off in x; median 115.72. The good flight is dropped mid-way (t32, t44-52), not at the waypoint:
//!   the score aims every flight at the middle, so a moved middle reorders them. As a ball (`ball`, scored
//!   through any of it), steady but worse: medians 116.32 (`wr 1.5`) and 116.29 (`wr 2.5`), and 115.85-116.32
//!   with the old `pass 3`; the shortest way through a ball hugs a slit's edge, and aiming at the middle kept
//!   the flight off the walls. Untried: a field whose steps cost more near walls, so any ball over an opening
//!   would aim at its middle.
//! - Price schedules (`price A,B`, 2026-12-08; via slit A's middle, `rel ramp rough 0.005` unless said; best
//!   feasible polished and its roughness to t90): `price 3` 114.59, 43; unfaded (`nofade`) 114.61, 48; `10,3`
//!   114.59, 42-46 for the four best; `30,10,3` 114.60, 40; steps (`fine`), `30,10,3` 114.58, 41. Every one a
//!   smooth wave like the 527's (60), 0.7 faster than the 527's own controls so polished (115.29-115.30): a
//!   high price first irons out even a step seed's bumps, so the seed matters little. `polish 48` finds no
//!   more: only 18 finishes are 2 blocks apart.
//! - Steps near walls dearer in every field (`near R extra E`, 2026-12-08; `rel ramp rough 0.005`, `price 10,3`;
//!   over the 9 placements above: best feasible, median, then distinct binding sets (which boxes a polished flight
//!   comes within 0.05 of the margin of) per run and over all 9): the waypoint aimed at its middle, unweighted,
//!   114.59 at three placements, median 114.92, 8.0 and 27; weighted `near 1 extra 1`, median 117.30, 3.6 and 13:
//!   slower and fewer routes. Balls, `near 1 extra 1` median 116.34 (56 sets over all), `near 1.5 extra 3` 116.02
//!   (51): more routes, all slower. Open, no waypoint (through C): 132.9 unweighted, 140.7 and 136.5 weighted. So
//!   pushing flights off walls puts the beam in no better basin here.
//!
//! `cargo run --release -p academy --bin beam -- PHASE`

#[path = "beam/full.rs"]
mod full;
#[path = "beam/lib.rs"]
mod lib;
#[path = "beam/paths.rs"]
mod paths;

use std::path::Path;
use std::time::Instant;

use rayon::prelude::*;
use serde::Serialize;

use etas::course::Course;
use etas::search::{Carry, Field, Grid, Opts as BeamOpts, Prim, beam, taut};
use etas::solve::bounces::{flight, state_at};
use etas::solve::ddp::{Goal, Opts, Problem, Rate, U, X, control, lead_of};
use etas::solve::gate::Gate;
use etas::solve::smooth::DELTA;
use etas::solve::walls::Walls;
use etas::trajectory::Trajectory;
use sim::generic::Generic;
use world::World;

/// As `door`: the flight whose door state starts the search, the door plane, and the value solves' margin.
const REFERENCE: &str = "runs/slabland/f527_0.3.traj.jsonl";
const DOOR_Z: f64 = 205.0;
const MARGIN: f64 = 0.008;
const LOOSE: f64 = 0.003;
/// The field's cell, blocks. why 0.5? the hall's window slits are about a block wide.
const CELL: f64 = 0.5;

fn g2() -> Gate {
    Gate {
        axis: 1,
        sign: -1.0,
        at: -152.0,
        lo: [-17.0, 19.7],
        hi: [33.0, 69.7],
    }
}

struct Reference {
    x: Vec<X>,
    u: Vec<U>,
    yaw: f64,
    pitch: f64,
    /// The yaw rate and pitch rate the door state was flown with, degrees a tick.
    rates: [f64; 2],
    /// The look of each input from two ticks before the door state on, `[yaw, pitch]` degrees.
    looks: Vec<[f64; 2]>,
}

fn reference(dir: &Path) -> Result<Reference, String> {
    let rec = Trajectory::read(&dir.join(REFERENCE))?;
    let exit = (1..rec.rows.len())
        .find(|&t| state_at(&rec, t).position[2] < DOOR_Z)
        .ok_or("no exit")?;
    let n = rec.rows.len();
    let x: Vec<X> = (exit..n).map(|t| flight(state_at(&rec, t))).collect();
    let u = (exit..n - 1)
        .map(|t| {
            let i = &rec.rows[t].input;
            control(lead_of(&flight(state_at(&rec, t)), i.yaw), i.pitch)
        })
        .collect();
    // the look the door state was flown with: the tick before it
    let i = &rec.rows[exit - 1].input;
    let h = &rec.rows[exit - 2].input;
    Ok(Reference {
        x,
        u,
        yaw: i.yaw,
        pitch: i.pitch,
        rates: [i.yaw - h.yaw, i.pitch - h.pitch],
        looks: rec.rows[exit - 2..]
            .iter()
            .map(|r| [r.input.yaw, r.input.pitch])
            .collect(),
    })
}

fn walls_for(w: &World, r: &Reference) -> Walls {
    let pts: Vec<[f64; 3]> = r.x.iter().take(200).map(|x| [x[0], x[1], x[2]]).collect();
    Walls::around(w, &pts, 14.0, 1.0)
}

/// The hall's north wall, through its middle: every way from the hall to the shaft crosses it.
const WALL_Z: f64 = 100.5;

/// An opening in the hall's north wall: its bounds `[x0, y0, x1, y1]`, and its free cells as runs along x,
/// `[x0, x1, y]`.
struct Opening {
    bounds: [f64; 4],
    runs: Vec<[f64; 3]>,
}

const SCAN: f64 = 0.25;

/// The openings in the hall's north wall: connected free cells (4 neighbors, `SCAN` apart) on the plane
/// `z = WALL_Z`, west first.
fn openings(walls: &Walls) -> Vec<Opening> {
    let (x0, y0, h) = (-60.0, 170.0, SCAN);
    let (nx, ny) = (281, 141);
    let free: Vec<bool> = (0..nx * ny)
        .map(|k| {
            let p = [x0 + (k % nx) as f64 * h, y0 + (k / nx) as f64 * h, WALL_Z];
            walls.covers(p) && walls.clearance(p, p).0 >= MARGIN
        })
        .collect();
    let mut label = vec![usize::MAX; nx * ny];
    let mut n = 0;
    for k in 0..nx * ny {
        if !free[k] || label[k] != usize::MAX {
            continue;
        }
        let mut stack = vec![k];
        label[k] = n;
        while let Some(c) = stack.pop() {
            let (cx, cy) = (c % nx, c / nx);
            for (dx, dy) in [(1i64, 0i64), (-1, 0), (0, 1), (0, -1)] {
                let (mx, my) = (cx as i64 + dx, cy as i64 + dy);
                if mx < 0 || my < 0 || mx >= nx as i64 || my >= ny as i64 {
                    continue;
                }
                let m = my as usize * nx + mx as usize;
                if free[m] && label[m] == usize::MAX {
                    label[m] = n;
                    stack.push(m);
                }
            }
        }
        n += 1;
    }
    let mut out: Vec<Opening> = (0..n)
        .map(|_| Opening {
            bounds: [
                f64::INFINITY,
                f64::INFINITY,
                f64::NEG_INFINITY,
                f64::NEG_INFINITY,
            ],
            runs: vec![],
        })
        .collect();
    for cy in 0..ny {
        let mut cx = 0;
        while cx < nx {
            let l = label[cy * nx + cx];
            if l == usize::MAX {
                cx += 1;
                continue;
            }
            let start = cx;
            while cx < nx && label[cy * nx + cx] == l {
                cx += 1;
            }
            let (a, b, y) = (
                x0 + start as f64 * h,
                x0 + (cx - 1) as f64 * h,
                y0 + cy as f64 * h,
            );
            let o = &mut out[l];
            o.bounds = [
                o.bounds[0].min(a),
                o.bounds[1].min(y),
                o.bounds[2].max(b),
                o.bounds[3].max(y),
            ];
            o.runs.push([a, b, y]);
        }
    }
    out.sort_by(|a, b| a.bounds[0].total_cmp(&b.bounds[0]));
    out
}

/// `walls` with every opening of the north wall but `keep` shut by a thin slab over its free cells, for a field
/// held to one opening.
fn through(walls: &Walls, keep: usize) -> Walls {
    let h = SCAN / 2.0 + 0.01;
    let shut: Vec<world::Aabb> = openings(walls)
        .iter()
        .enumerate()
        .filter(|&(i, _)| i != keep)
        .flat_map(|(_, o)| {
            o.runs.iter().map(|r| world::Aabb {
                min: [r[0] - h, r[2] - h, WALL_Z - 0.05],
                max: [r[1] + h, r[2] + h, WALL_Z + 0.05],
            })
        })
        .collect();
    walls.with_boxes(&shut)
}

fn grid(walls: &Walls) -> Grid {
    let g = g2();
    let lo = walls.lo.map(|v| v as f64);
    let hi = walls.hi.map(|v| v as f64 + 1.0);
    Grid::new(walls, lo, hi, CELL, MARGIN, move |p| {
        -p[1] > g.at && p[0] >= g.lo[0] && p[0] <= g.hi[0] && p[2] >= g.lo[1] && p[2] <= g.hi[1]
    })
}

/// Alternative routes from `start` by the penalty method: each route the shortest path under weights raised by
/// `by` within `radius` blocks of every route before it, with the field it was found in.
fn routes(
    walls: &Walls,
    start: [f64; 3],
    k: usize,
    radius: f64,
    by: f32,
) -> Vec<(Field, Vec<[f64; 3]>)> {
    let g = grid(walls);
    let mut w = vec![1.0f32; g.free.len()];
    let mut out = Vec::new();
    for _ in 0..k {
        let f = g.field(Some(&w));
        let path = g.path(&f, start);
        g.penalize(&mut w, &path, radius, by);
        out.push((f, path));
    }
    out
}

/// A path's length, and where it crosses the north wall (`x`, `y`), if it does.
fn describe(path: &[[f64; 3]]) -> (f64, Option<[f64; 2]>) {
    let len = path
        .windows(2)
        .map(|w| {
            (0..3)
                .map(|i| (w[1][i] - w[0][i]).powi(2))
                .sum::<f64>()
                .sqrt()
        })
        .sum();
    let cross = path
        .windows(2)
        .find(|w| (w[0][2] - WALL_Z) * (w[1][2] - WALL_Z) <= 0.0)
        .map(|w| {
            let t = (WALL_Z - w[0][2]) / (w[1][2] - w[0][2]).min(-1e-12);
            [
                w[0][0] + t * (w[1][0] - w[0][0]),
                w[0][1] + t * (w[1][1] - w[0][1]),
            ]
        });
    (len, cross)
}

fn list_routes(dir: &Path, w: &World, args: &[String]) -> Result<(), String> {
    let get = |k: &str, d: f64| -> f64 {
        args.iter()
            .position(|a| a == k)
            .and_then(|i| args.get(i + 1))
            .and_then(|v| v.parse().ok())
            .unwrap_or(d)
    };
    let r = reference(dir)?;
    let walls = walls_for(w, &r);
    let t0 = Instant::now();
    let rs = routes(
        &walls,
        [r.x[0][0], r.x[0][1], r.x[0][2]],
        get("k", 8.0) as usize,
        get("radius", 1.5),
        get("by", 3.0) as f32,
    );
    println!("{} routes in {:.1}s", rs.len(), t0.elapsed().as_secs_f64());
    let mut json = Vec::new();
    for (i, (_, p)) in rs.iter().enumerate() {
        let (len, cross) = describe(p);
        println!(
            "route {i}: length {len:.1}, crosses the north wall at {:?}",
            cross.map(|c| [(c[0] * 10.0).round() / 10.0, (c[1] * 10.0).round() / 10.0])
        );
        json.push(p.clone());
    }
    std::fs::create_dir_all(dir.join("runs/beam")).map_err(|e| e.to_string())?;
    std::fs::write(
        dir.join("runs/beam/routes.json"),
        serde_json::to_string(&json).map_err(|e| e.to_string())?,
    )
    .map_err(|e| e.to_string())?;
    Ok(())
}

/// The lower bound on the distance from `p` to `g2`'s goal (below its plane, in its window), for A*.
fn to_g2(p: [f64; 3]) -> f64 {
    let g = g2();
    let out = |v: f64, lo: f64, hi: f64| (lo - v).max(v - hi).max(0.0);
    let d = [
        out(p[0], g.lo[0], g.hi[0]),
        (p[1] + g.at).max(0.0),
        out(p[2], g.lo[1], g.hi[1]),
    ];
    d.iter().map(|v| v * v).sum::<f64>().sqrt()
}

/// Where a taut route's last point slides to: the point of `g2`'s plane, in its window, nearest the point
/// before it.
fn onto_g2(prev: [f64; 3], _last: [f64; 3]) -> [f64; 3] {
    let g = g2();
    [
        prev[0].clamp(g.lo[0], g.hi[0]),
        -g.at - 0.01,
        prev[2].clamp(g.lo[1], g.hi[1]),
    ]
}

fn list_taut(dir: &Path, w: &World, args: &[String]) -> Result<(), String> {
    let get = |k: &str, d: f64| -> f64 {
        args.iter()
            .position(|a| a == k)
            .and_then(|i| args.get(i + 1))
            .and_then(|v| v.parse().ok())
            .unwrap_or(d)
    };
    let d = taut::Opts::default();
    let o = taut::Opts {
        samples: get("samples", d.samples as f64) as usize,
        sigma: get("sigma", d.sigma),
        scale: get("scale", d.scale),
        seed: get("seed", d.seed as f64) as u64,
        margin: get("margin", d.margin),
        rounds: get("rounds", d.rounds as f64) as usize,
        width: get("width", d.width),
        sweeps: get("sweeps", d.sweeps as f64) as usize,
        ..d
    };
    let r = reference(dir)?;
    let walls = walls_for(w, &r);
    let t0 = Instant::now();
    // at the taut margin, so a grid path's points start clear of it
    let gate = g2();
    let g = Grid::new(
        &walls,
        walls.lo.map(|v| v as f64),
        walls.hi.map(|v| v as f64 + 1.0),
        CELL,
        o.margin,
        move |p| -p[1] > gate.at && gate.in_window(&[p[0], p[1], p[2], 0.0, 0.0, 0.0]),
    );
    let start = [r.x[0][0], r.x[0][1], r.x[0][2]];
    let rs = taut::routes(&g, &walls, start, &o, to_g2, onto_g2);
    println!(
        "{} routes from {} samples in {:.1}s",
        rs.len(),
        o.samples,
        t0.elapsed().as_secs_f64()
    );
    let holes = openings(&walls);
    let through: Vec<Option<usize>> = rs.iter().map(|r| opening_of(&holes, &r.path)).collect();
    for (i, route) in rs.iter().enumerate() {
        let (_, cross) = describe(&route.path);
        let (grid_len, _) = describe(&route.grid);
        println!(
            "route {i}: length {:.1} (grid {grid_len:.1}), {} samples, {} corners, clearance {:.3}, opening {:?} at {:?}",
            route.length,
            route.count,
            route.path.len() - 2,
            route.clearance,
            through[i],
            cross.map(|c| [(c[0] * 10.0).round() / 10.0, (c[1] * 10.0).round() / 10.0])
        );
    }
    std::fs::create_dir_all(dir.join("runs/beam")).map_err(|e| e.to_string())?;
    std::fs::write(
        dir.join("runs/beam/taut.json"),
        serde_json::to_string(&rs).map_err(|e| e.to_string())?,
    )
    .map_err(|e| e.to_string())?;
    if args.iter().any(|a| a == "view") {
        // the shortest through each opening, then the shortest of the rest
        let mut pick: Vec<usize> = Vec::new();
        for (i, t) in through.iter().enumerate() {
            if !pick.iter().any(|&j| through[j] == *t) {
                pick.push(i);
            }
        }
        let rest: Vec<usize> = (0..rs.len()).filter(|i| !pick.contains(i)).collect();
        pick.extend(rest);
        pick.truncate(6);
        pick.sort();
        let shown: Vec<(usize, &taut::Route)> = pick.iter().map(|&i| (i, &rs[i])).collect();
        draw_taut(dir, w, &shown, &through)?;
    }
    Ok(())
}

/// Which of `holes` (as `openings`, the first, the whole plane round the wall, left out) `path` crosses the north
/// wall through.
fn opening_of(holes: &[Opening], path: &[[f64; 3]]) -> Option<usize> {
    let (_, cross) = describe(path);
    let c = cross?;
    holes.iter().enumerate().skip(1).find_map(|(k, h)| {
        let b = h.bounds;
        (c[0] >= b[0] - 1.0 && c[0] <= b[2] + 1.0 && c[1] >= b[1] - 1.0 && c[1] <= b[3] + 1.0)
            .then_some(k)
    })
}

/// Routes over the world (at most 6, as `(index, route)`), to `runs/beam/taut_*.png`: from above, from the
/// south, the north wall's slab from the south, and from above and behind.
fn draw_taut(
    dir: &Path,
    w: &World,
    rs: &[(usize, &taut::Route)],
    through: &[Option<usize>],
) -> Result<(), String> {
    use view::{Camera, Marker, Scene, Stroke, WorldStyle, color, tools};
    let scene = Scene::new(w)?;
    let pts: Vec<[f64; 3]> = rs.iter().flat_map(|r| r.1.path.clone()).collect();
    let mut lo = [f64::INFINITY; 3];
    let mut hi = [f64::NEG_INFINITY; 3];
    for p in &pts {
        for i in 0..3 {
            lo[i] = lo[i].min(p[i] - 3.0);
            hi[i] = hi[i].max(p[i] + 3.0);
        }
    }
    let names: Vec<String> = rs
        .iter()
        .map(|(i, r)| {
            let hole = through[*i].map_or("?".to_string(), |k| k.to_string());
            format!("{i}: {:.1}, opening {hole} ({}x)", r.length, r.count)
        })
        .collect();
    let keys: Vec<(&str, view::Color)> = names
        .iter()
        .enumerate()
        .map(|(i, n)| (n.as_str(), color::series(i)))
        .collect();
    let views = [
        (
            "top",
            Camera::top(&[lo, hi]),
            WorldStyle::new().inside(lo, hi),
        ),
        (
            "south",
            Camera::side(&[lo, hi], 180.0),
            WorldStyle::new().inside(lo, hi),
        ),
        (
            "wall",
            Camera::side(&[lo, hi], 180.0),
            WorldStyle::new().slice(2, WALL_Z - 1.0, WALL_Z + 1.0),
        ),
        (
            "orbit",
            Camera::fit(&[lo, hi]).perspective(),
            WorldStyle::new().inside(lo, hi),
        ),
    ];
    for (name, cam, style) in views {
        let mut f = scene.frame(&cam, 1500, 1100);
        f.style(style);
        for (i, (_, r)) in rs.iter().enumerate().rev() {
            let c = color::series(i);
            f.polyline(&r.path, Stroke::new(c, 2.5).occluded(0.6));
            for p in &r.path[1..r.path.len() - 1] {
                f.point(*p, Marker::circle(c, 5.0).occluded(0.6));
            }
        }
        f.point(pts[0], Marker::circle(color::WHITE, 10.0));
        tools::rulers(&mut f);
        tools::compass(&mut f, None);
        tools::legend(&mut f, &keys);
        tools::title(&mut f, &format!("taut routes door to g2, from {name}"));
        f.finish()
            .save(dir.join(format!("runs/beam/taut_{name}.png")))?;
    }
    Ok(())
}

/// `between I J`: how wide an obstacle lies between routes `I` and `J` of `runs/beam/taut.json`.
fn between(dir: &Path, w: &World, args: &[String]) -> Result<(), String> {
    let r = reference(dir)?;
    let walls = walls_for(w, &r);
    let rs: Vec<serde_json::Value> = serde_json::from_str(
        &std::fs::read_to_string(dir.join("runs/beam/taut.json")).map_err(|e| e.to_string())?,
    )
    .map_err(|e| e.to_string())?;
    let path = |k: &String| -> Result<Vec<[f64; 3]>, String> {
        let k: usize = k.parse().map_err(|_| "between I J")?;
        serde_json::from_value(rs.get(k).ok_or("no such route")?["path"].clone())
            .map_err(|e| e.to_string())
    };
    let (a, b) = (
        path(args.first().ok_or("between I J")?)?,
        path(args.get(1).ok_or("between I J")?)?,
    );
    println!("{:.2}", taut::between(&walls, &a, &b));
    Ok(())
}

fn field(walls: &Walls) -> Field {
    let g = g2();
    let lo = walls.lo.map(|v| v as f64);
    let hi = walls.hi.map(|v| v as f64 + 1.0);
    Field::geodesic(walls, lo, hi, CELL, MARGIN, move |p| {
        -p[1] > g.at && p[0] >= g.lo[0] && p[0] <= g.hi[0] && p[2] >= g.lo[1] && p[2] <= g.hi[1]
    })
}

fn gate_problem<'a>(walls: &'a Walls, x0: X, cap: usize) -> Problem<'a> {
    let g = g2();
    let goal = Goal::Gate {
        normal: g.normal(),
        at: g.at,
        cap,
        lo: [g.lo[0], f64::NEG_INFINITY, g.lo[1]],
        hi: [g.hi[0], f64::INFINITY, g.hi[1]],
    };
    Problem {
        kernel: Generic::default(),
        walls,
        x0,
        goal,
        opts: Opts {
            tol: 1e-6,
            margin: MARGIN,
            ..Opts::default()
        },
    }
}

/// The field's downhill direction at `p`, unit, by central differences.
fn downhill(f: &Field, p: [f64; 3]) -> [f64; 3] {
    let e = 0.25;
    let g: [f64; 3] = std::array::from_fn(|i| {
        let (mut a, mut b) = (p, p);
        a[i] += e;
        b[i] -= e;
        let (fa, fb) = (f.at(a), f.at(b));
        if fa.is_finite() && fb.is_finite() {
            (fb - fa) / (2.0 * e)
        } else {
            0.0
        }
    });
    let n = g.iter().map(|v| v * v).sum::<f64>().sqrt().max(1e-9);
    g.map(|v| v / n)
}

fn along(dir: &Path, w: &World) -> Result<(), String> {
    let r = reference(dir)?;
    let walls = walls_for(w, &r);
    for (i, b) in openings(&walls).iter().map(|o| o.bounds).enumerate() {
        println!(
            "opening {i}: x {:.2}..{:.2}, y {:.2}..{:.2}",
            b[0], b[2], b[1], b[3]
        );
    }
    let t0 = Instant::now();
    let f = field(&walls);
    let finite = f.d.iter().filter(|v| v.is_finite()).count();
    println!(
        "field: dims {:?} ({} cells, {} reach the gate) in {:.1}s",
        f.dims,
        f.d.len(),
        finite,
        t0.elapsed().as_secs_f64()
    );
    let end = r.x.iter().position(|x| x[1] < 152.0).ok_or("no g2")?;
    let prev = &r.x[end - 1];
    let tau = (prev[1] - 152.0) / (prev[1] - r.x[end][1]);
    let arrive = (end - 1) as f64 + tau;
    println!("the 527 reaches g2 {arrive:.2} ticks after its door state");
    let mut csv = String::from("t,left,dist,speed,along,y\n");
    for (t, x) in r.x[..end].iter().enumerate() {
        let p = [x[0], x[1], x[2]];
        let d = f.at(p);
        let dh = downhill(&f, p);
        let sp = (x[3] * x[3] + x[4] * x[4] + x[5] * x[5]).sqrt();
        let al = x[3] * dh[0] + x[4] * dh[1] + x[5] * dh[2];
        csv += &format!(
            "{t},{:.3},{d:.3},{sp:.4},{al:.4},{:.3}\n",
            arrive - t as f64,
            x[1]
        );
        if t % 10 == 0 {
            println!(
                "t{t:3}: left {:6.2} dist {d:7.2} speed {sp:.3} along {al:.3} y {:.1}",
                arrive - t as f64,
                x[1]
            );
        }
    }
    std::fs::create_dir_all(dir.join("runs/beam")).map_err(|e| e.to_string())?;
    std::fs::write(dir.join("runs/beam/along.csv"), csv).map_err(|e| e.to_string())?;
    Ok(())
}

#[derive(Serialize)]
struct Flown {
    beam: f64,
    polished: Option<f64>,
    feasible: bool,
    path: Vec<[f64; 3]>,
    polished_path: Vec<[f64; 3]>,
    /// Polished controls as `[yaw, pitch]` degrees.
    /// The polished flight's yaw and pitch, degrees.
    look: Vec<[f64; 2]>,
    /// The beam's.
    beam_look: Vec<[f64; 2]>,
    /// Where the polished flight binds: per tick whose legs come within 0.05 blocks of the margin, the tick and
    /// the box nearest. why? flights that bind on different boxes are different routes, which a time alone hides.
    binds: Vec<(usize, usize)>,
    /// The beam's primitive each step: yaw rate, pitch, and whether relative.
    prims: Vec<(f64, f64, bool)>,
}

#[derive(Serialize)]
struct Out {
    args: Vec<String>,
    reference: f64,
    reference_path: Vec<[f64; 3]>,
    finishes: usize,
    steps: Vec<[usize; 3]>,
    kept: Vec<Vec<X>>,
    hold: usize,
    seconds: f64,
    flights: Vec<Flown>,
}

/// The primitives of set `kind`; with `snap`, also each yaw rate with pitch snapping to level; with `rel`, also
/// the relative ones (`Prim::rel`). why these sizes? the 527 changes its pitch rate by up to about 5 degrees a
/// tick a tick going into a dive, and its yaw rate by under 1.
fn prims(kind: &str, snap: bool, rel: bool, arc: bool, extra: &[f64]) -> Vec<Prim> {
    let (rates, pitches): (Vec<f64>, Vec<f64>) = match kind {
        "coarse" => (
            vec![-12.0, -5.0, -2.0, 0.0, 2.0, 5.0, 12.0],
            vec![-40.0, -20.0, -8.0, 0.0, 10.0, 25.0, 45.0, 70.0],
        ),
        "fine" => (
            vec![
                -20.0, -12.0, -7.0, -4.0, -2.0, -1.0, 0.0, 1.0, 2.0, 4.0, 7.0, 12.0, 20.0,
            ],
            vec![
                -50.0, -35.0, -22.0, -12.0, -6.0, -2.0, 0.0, 4.0, 10.0, 18.0, 28.0, 40.0, 55.0,
                75.0,
            ],
        ),
        // as `fine`, and up to the pole: for `tau` and `ramp`, which clamp pitch to `etas::search::PITCH_RANGE`
        "smooth" => (
            vec![
                -20.0, -12.0, -7.0, -4.0, -2.0, -1.0, 0.0, 1.0, 2.0, 4.0, 7.0, 12.0, 20.0,
            ],
            vec![
                -50.0, -35.0, -22.0, -12.0, -6.0, -2.0, 0.0, 4.0, 10.0, 18.0, 28.0, 40.0, 55.0,
                75.0, 90.0,
            ],
        ),
        // `look`: held controls, the lead off the velocity's heading and pitch (`etas::search::Prim::look`)
        "look" => (
            vec![
                -180.0, -150.0, -110.0, -70.0, -40.0, -20.0, -10.0, -5.0, -2.0, 0.0, 2.0, 5.0, 10.0, 20.0, 40.0,
                70.0, 110.0, 150.0,
            ],
            vec![
                -50.0, -35.0, -22.0, -12.0, -6.0, -2.0, 0.0, 4.0, 10.0, 18.0, 28.0, 40.0, 55.0, 75.0, 90.0,
            ],
        ),
        "none" => (vec![], vec![]),
        _ => panic!("prims {kind}?"),
    };
    // `arc`: straight down too, where its yaw turns fastest
    let pitches = if arc && !pitches.contains(&90.0) {
        [pitches, vec![90.0]].concat()
    } else {
        pitches
    };
    // `pextra P,...`: more pitch targets. why? with `arc`, a yaw rate at 90 is a half turn, and the 527 turns
    // its heading 130 degrees at 89.8-90 in its t16-21 pull-out, a few degrees a tick of yaw at a hundredth of one
    // of arc: `fine` has nothing between 75 and the pole
    let more: Vec<f64> = extra.iter().copied().filter(|p| !pitches.contains(p)).collect();
    let pitches = [pitches, more].concat();
    let look = kind == "look";
    let level = snap.then_some((0.0, true));
    let mut ps: Vec<Prim> = rates
        .iter()
        .flat_map(|&rate| {
            pitches
                .iter()
                .map(|&p| (p, false))
                .chain(level)
                .map(move |(pitch, snap)| Prim {
                    rate,
                    pitch,
                    snap,
                    rel: false,
                    look,
                })
        })
        .collect();
    if rel {
        for rate in [-1.0, -0.3, 0.0, 0.3, 1.0] {
            for pitch in [-6.0, -3.0, -1.5, -0.5, 0.0, 0.5, 1.5, 3.0, 6.0] {
                ps.push(Prim {
                    rate,
                    pitch,
                    snap: false,
                    rel: true,
                    look: false,
                });
            }
        }
    }
    ps
}

fn path(x: &[X]) -> Vec<[f64; 3]> {
    x.iter().map(|x| [x[0], x[1], x[2]]).collect()
}

/// The greatest distance between two paths at equal ticks, over the shorter.
fn apart(a: &[X], b: &[X]) -> f64 {
    a.iter()
        .zip(b)
        .map(|(p, q)| (0..3).map(|i| (p[i] - q[i]).powi(2)).sum::<f64>().sqrt())
        .fold(0.0, f64::max)
}

/// A key's value in `args` (`key value`), else `d`.
fn arg(args: &[String], k: &str, d: f64) -> f64 {
    args.iter()
        .position(|a| a == k)
        .and_then(|i| args.get(i + 1))
        .and_then(|v| v.parse().ok())
        .unwrap_or(d)
}

/// The beam's options from `args`' keys (as `run` lists them), starting at yaw and pitch rates `start`.
fn beam_opts(args: &[String], start: [f64; 2]) -> BeamOpts {
    let get = |k: &str, d: f64| arg(args, k, d);
    let kind = args
        .iter()
        .position(|a| a == "prims")
        .and_then(|i| args.get(i + 1))
        .map_or("coarse", |s| s.as_str());
    BeamOpts {
        prims: prims(
            kind,
            args.iter().any(|a| a == "snap"),
            args.iter().any(|a| a == "rel"),
            args.iter().any(|a| a == "arc"),
            &args
                .iter()
                .position(|a| a == "pextra")
                .map_or(Vec::new(), |i| args[i + 1].split(',').map(|q| q.parse().expect("pextra P,...")).collect()),
        ),
        hold: get("hold", 4.0) as usize,
        pitch_step: get("pstep", 90.0),
        carry: if args.iter().any(|a| a == "ramp") {
            Carry::Ramp
        } else if args.iter().any(|a| a == "tau") {
            Carry::Damp(get("tau", 2.0))
        } else {
            Carry::Step
        },
        start,
        rough: get("rough", 0.0),
        arc: args.iter().any(|a| a == "arc"),
        margin: MARGIN,
        tail_margin: MARGIN - LOOSE,
        width: get("width", 3000.0) as usize,
        fine: [0.25, 0.02],
        quota: (
            get("quota", 2.0),
            get("vquota", 0.1),
            get("per", 4.0) as usize,
        ),
        reserve: (get("rcell", 4.0), get("slack", 15.0), get("rfrac", 0.5)),
        arc_floor: get("afloor", 0.0),
        spread: (get("scell", 1.0), get("svcell", 0.05), get("spread", 0.0) as usize),
        sides: {
            let (hist, ahead) = (
                args.iter().any(|a| a == "history"),
                get("ahead", 0.0) as usize,
            );
            (hist || ahead > 0).then(|| etas::search::Sides {
                reach: get("reach", 0.5),
                history: hist,
                ahead,
                per: get("cper", 2.0) as usize,
                slack: get("slack", 15.0),
                frac: get("rfrac", 0.5),
            })
        },
        past_first: 12,
        finish_phase: 0,
        cap: 200,
    }
}

/// A waypoint: the point, the field to it, and the distance from it on to the gate through the waypoints after it
/// (0 where the field already counts it).
type Waypoint = ([f64; 3], Field, f64);

fn run(dir: &Path, w: &World, args: &[String]) -> Result<(), String> {
    let name = args.first().ok_or("run NAME")?;
    let get = |k: &str, d: f64| arg(args, k, d);
    let r = reference(dir)?;
    let walls = walls_for(w, &r);
    // `waypoint K`: route K's most distinctive point `w`, the field to it, and the free field
    let way: Option<([f64; 3], Field, Field, f64)> = match args
        .iter()
        .position(|a| a == "waypoint")
        .and_then(|i| args.get(i + 1))
    {
        Some(k) => {
            let k: usize = k.parse().map_err(|_| "waypoint K")?;
            let start = [r.x[0][0], r.x[0][1], r.x[0][2]];
            let n = get("of", 5.0) as usize;
            let rs = routes(
                &walls,
                start,
                n.max(k + 1),
                get("radius", 8.0),
                get("by", 2.0) as f32,
            );
            let dist = |a: [f64; 3], b: [f64; 3]| {
                (0..3).map(|i| (a[i] - b[i]).powi(2)).sum::<f64>().sqrt()
            };
            // the point of route k farthest from every other route
            let far = |p: [f64; 3]| {
                rs.iter()
                    .enumerate()
                    .filter(|&(j, _)| j != k)
                    .map(|(_, (_, q))| q.iter().map(|&x| dist(p, x)).fold(f64::INFINITY, f64::min))
                    .fold(f64::INFINITY, f64::min)
            };
            // its pinch: of its points at least `apart` blocks from every other route, the one nearest a wall (`byfree`:
            // with the least free space within `pinch` blocks). why not the farthest? routes spread most in open rooms
            // past the choice, not where it is made
            let apart = get("apart", 3.0);
            let g = grid(&walls);
            let by_free = args.iter().any(|a| a == "byfree");
            let key = |p: [f64; 3]| {
                let pinch = if by_free {
                    g.free_fraction(p, get("pinch", 2.0))
                } else {
                    walls.clearance(p, p).0
                };
                (pinch, -far(p))
            };
            if std::env::var_os("BEAM_WAY_DEBUG").is_some() {
                for p in rs[k].1.iter().filter(|p| (p[2] - WALL_Z).abs() < 3.0) {
                    println!("  {p:?}: far {:.2} free {:.3}", far(*p), key(*p).0);
                }
            }
            let w = rs[k]
                .1
                .iter()
                .copied()
                .filter(|&p| far(p) >= apart)
                .min_by(|&a, &b| key(a).partial_cmp(&key(b)).unwrap())
                .ok_or("route shares every point")?;
            let free = g.field(None);
            let to_w = g.field_to(&g.ball(w, 1.0), None);
            let rest = free.at(w);
            println!(
                "waypoint {k}: {:?}, {:.1} from other routes, {rest:.1} from the gate; the door state's distance through it {:.1}",
                w.map(|v| (v * 10.0).round() / 10.0),
                far(w),
                to_w.at(start) + rest
            );
            Some((w, to_w, free, rest))
        }
        None => None,
    };
    // `taut K`: route K of `runs/beam/taut.json`, to follow by its corners (`follow corners`) or in a corridor
    // round it (`follow corridor`)
    let followed: Option<Vec<[f64; 3]>> = match args
        .iter()
        .position(|a| a == "taut")
        .and_then(|i| args.get(i + 1))
    {
        Some(k) => {
            let k: usize = k.parse().map_err(|_| "taut K")?;
            let rs: Vec<serde_json::Value> = serde_json::from_str(
                &std::fs::read_to_string(dir.join("runs/beam/taut.json"))
                    .map_err(|e| e.to_string())?,
            )
            .map_err(|e| e.to_string())?;
            let p: Vec<[f64; 3]> =
                serde_json::from_value(rs.get(k).ok_or("no such taut route")?["path"].clone())
                    .map_err(|e| e.to_string())?;
            println!(
                "taut {k}: length {:.1}, opening {:?}",
                taut::length(&p),
                opening_of(&openings(&walls), &p)
            );
            Some(p)
        }
        None => None,
    };
    let follow = args
        .iter()
        .position(|a| a == "follow")
        .and_then(|i| args.get(i + 1))
        .map(|s| s.as_str());
    // `near R extra E`: every field's steps within R blocks of a wall cost up to 1 + E times more. why? a field's
    // shortest ways hug walls, so the score aims flights at them; this may put the beam in better basins
    let near: Option<Vec<f32>> = args
        .iter()
        .any(|a| a == "near")
        .then(|| grid(&walls).near_walls(&walls, get("near", 1.0), get("extra", 1.0)));
    let f = match args
        .iter()
        .position(|a| a == "through")
        .and_then(|i| args.get(i + 1))
    {
        Some(k) => {
            let k: usize = k.parse().map_err(|_| "through K")?;
            let held = through(&walls, k);
            let f = field(&held);
            let p = [r.x[0][0], r.x[0][1], r.x[0][2]];
            println!(
                "through opening {k}: {:?}; the door state's distance {:.1} (all open: {:.1})",
                openings(&walls)[k].bounds,
                f.at(p),
                field(&walls).at(p)
            );
            f
        }
        None => match args
            .iter()
            .position(|a| a == "route")
            .and_then(|i| args.get(i + 1))
        {
            Some(k) => {
                let k: usize = k.parse().map_err(|_| "route K")?;
                let start = [r.x[0][0], r.x[0][1], r.x[0][2]];
                let (f, p) = routes(
                    &walls,
                    start,
                    k + 1,
                    get("radius", 1.5),
                    get("by", 3.0) as f32,
                )
                .pop()
                .unwrap();
                let (len, cross) = describe(&p);
                println!("route {k}: length {len:.1}, crosses the north wall at {cross:?}");
                match args.iter().position(|a| a == "corridor") {
                    // true distances within `corridor` blocks of the route, `outside` times them beyond
                    Some(_) => grid(&walls).field(Some(&grid(&walls).corridor(
                        &p,
                        get("corridor", 3.0),
                        get("outside", 3.0) as f32,
                    ))),
                    None => f,
                }
            }
            None => match (&followed, follow) {
                // true distances within `corridor` blocks of the path, `outside` times them beyond
                (Some(p), Some("corridor")) => {
                    let g = grid(&walls);
                    let dense = taut::resample(p, (taut::length(p) / 0.5).ceil() as usize + 1);
                    let f = g.field(Some(&g.corridor(
                        &dense,
                        get("corridor", 3.0),
                        get("outside", 3.0) as f32,
                    )));
                    println!(
                        "corridor {} outside {}: the door state's distance {:.1}",
                        get("corridor", 3.0),
                        get("outside", 3.0),
                        f.at(p[0])
                    );
                    f
                }
                _ => grid(&walls).field(near.as_deref()),
            },
        },
    };
    let o = beam_opts(args, r.rates);
    let (speed, gain, eff) = (get("speed", 1.85), get("gain", 0.0), get("eff", 0.54));
    let energy = args.iter().any(|a| a == "energy");
    // ticks to go. `energy`: the free distance at a fraction `eff` of the speed the flight's energy is worth
    // at the gate's height, `sqrt(s^2 + 2 g (y - 152))`; else at a cruising speed, less a credit for speed
    // toward the gate
    // waypoints in order: each the point, the field to it, and the distance from it on through the rest to the
    // gate; then the free field. Hand-placed (`via`), else the one `waypoint K` picked.
    let hand: Vec<[f64; 3]> = args
        .iter()
        .enumerate()
        .filter(|(_, a)| *a == "via")
        .map(|(i, _)| -> Result<[f64; 3], String> {
            let v: Vec<f64> = args[i + 1..i + 4]
                .iter()
                .map(|a| a.parse::<f64>().map_err(|_| "via X Y Z".to_string()))
                .collect::<Result<_, _>>()?;
            Ok([v[0], v[1], v[2]])
        })
        .collect::<Result<_, _>>()?;
    // `follow corners`: the followed path's corners, a corner within `gap` blocks of the one kept before it left out
    let mut hand = hand;
    if let (Some(p), Some("corners")) = (&followed, follow) {
        let gap = get("gap", 3.0);
        for &c in &p[1..p.len() - 1] {
            let last = hand.last().copied().unwrap_or(p[0]);
            if (0..3).map(|i| (c[i] - last[i]).powi(2)).sum::<f64>().sqrt() >= gap {
                hand.push(c);
            }
        }
        println!(
            "follow corners: {} of {} as waypoints",
            hand.len(),
            p.len() - 2
        );
    }
    // `follow needed`: only the corners the free field would miss: in order, a corner is kept if the free descent
    // from the waypoint kept before it (the start, first) passes no nearer than `pass` blocks. why? off its
    // choices a route is best flown by the free field, as one hand-placed waypoint at the window shows
    if let (Some(p), Some("needed")) = (&followed, follow) {
        let g = grid(&walls);
        let free = g.field(None);
        let pass = get("pass", 3.0);
        let near = |path: &[[f64; 3]], c: [f64; 3]| {
            path.windows(2).any(|w| {
                let ab: [f64; 3] = std::array::from_fn(|i| w[1][i] - w[0][i]);
                let l2 = ab.iter().map(|v| v * v).sum::<f64>().max(1e-12);
                let t =
                    ((0..3).map(|i| (c[i] - w[0][i]) * ab[i]).sum::<f64>() / l2).clamp(0.0, 1.0);
                (0..3)
                    .map(|i| (w[0][i] + t * ab[i] - c[i]).powi(2))
                    .sum::<f64>()
                    .sqrt()
                    < pass
            })
        };
        let mut down = g.path(&free, p[0]);
        for &c in &p[1..p.len() - 1] {
            if !near(&down, c) {
                hand.push(c);
                down = g.path(&free, c);
            }
        }
        println!(
            "follow needed: {} of {} corners as waypoints",
            hand.len(),
            p.len() - 2
        );
    }
    // `ball`: a waypoint is a ball of `wr` blocks, passed on entering it. why not by default? as of 2026-12-08 it
    // flies 1-1.5 ticks worse than aiming at the middle: the shortest way through a ball hugs a slit's edge
    let centered = !args.iter().any(|a| a == "ball");
    let wr = get("wr", 1.5);
    let (ways, after): (Vec<Waypoint>, Option<Field>) = if !hand.is_empty() && !centered {
        let g = grid(&walls);
        let free = g.field(near.as_deref());
        // last first: each the distance through its ball, then on through the ones after it
        let mut fields: Vec<Field> = Vec::new();
        for &w in hand.iter().rev() {
            let f = g.through(
                &g.ball(w, wr),
                fields.last().unwrap_or(&free),
                near.as_deref(),
            );
            fields.push(f);
        }
        fields.reverse();
        let start = [r.x[0][0], r.x[0][1], r.x[0][2]];
        println!(
            "via {hand:?}, radius {wr}: the door state's distance through them {:.1} (free {:.1})",
            fields[0].at(start),
            free.at(start)
        );
        (
            hand.iter()
                .copied()
                .zip(fields)
                .map(|(w, f)| (w, f, 0.0))
                .collect(),
            Some(free),
        )
    } else if !hand.is_empty() {
        let g = grid(&walls);
        let free = g.field(near.as_deref());
        let to: Vec<Field> = hand
            .par_iter()
            .map(|&w| g.field_to(&g.ball(w, 1.0), near.as_deref()))
            .collect();
        let mut rest = vec![free.at(*hand.last().unwrap()); hand.len()];
        for i in (0..hand.len() - 1).rev() {
            rest[i] = to[i + 1].at(hand[i]) + rest[i + 1];
        }
        let start = [r.x[0][0], r.x[0][1], r.x[0][2]];
        println!(
            "via {hand:?}: the door state's distance through them {:.1} (free {:.1})",
            to[0].at(start) + rest[0],
            free.at(start)
        );
        (
            hand.iter()
                .copied()
                .zip(to)
                .zip(rest)
                .map(|((w, f), r)| (w, f, r))
                .collect(),
            Some(free),
        )
    } else if let Some((w, to_w, free, rest)) = way {
        (vec![(w, to_w, rest)], Some(free))
    } else {
        (vec![], None)
    };
    let pass = get("pass", if hand.is_empty() || centered { 3.0 } else { wr });
    // passed the next waypoint: a leg of the move within `pass` blocks of it
    let advance = |a: &X, b: &X, phase: u8| -> u8 {
        let Some((w, ..)) = ways.get(phase as usize) else {
            return phase;
        };
        let ab: [f64; 3] = std::array::from_fn(|i| b[i] - a[i]);
        let l2 = ab.iter().map(|v| v * v).sum::<f64>().max(1e-12);
        let t = ((0..3).map(|i| (w[i] - a[i]) * ab[i]).sum::<f64>() / l2).clamp(0.0, 1.0);
        let d = (0..3)
            .map(|i| (a[i] + t * ab[i] - w[i]).powi(2))
            .sum::<f64>()
            .sqrt();
        phase + u8::from(d < pass)
    };
    let score = |x: &X, phase: u8| {
        let p = [x[0], x[1], x[2]];
        let d = match ways.get(phase as usize) {
            Some((_, to, rest)) => to.at(p) + rest,
            None => after.as_ref().unwrap_or(&f).at(p),
        };
        if !d.is_finite() {
            return f64::INFINITY;
        }
        if energy {
            let s2 = x[3] * x[3] + x[4] * x[4] + x[5] * x[5];
            let se = (s2 + 2.0 * sim::generic::GRAVITY * (x[1] - 152.0))
                .max(0.01)
                .sqrt();
            return d / (eff * se);
        }
        let dh = downhill(&f, p);
        let al = x[3] * dh[0] + x[4] * dh[1] + x[5] * dh[2];
        d / speed - gain * al
    };
    let t0 = Instant::now();
    let rep = beam(
        &Generic::default(),
        &walls,
        &g2(),
        r.x[0],
        r.yaw,
        r.pitch,
        &o,
        score,
        advance,
    );
    let secs = t0.elapsed().as_secs_f64();
    println!(
        "beam: {} finishes in {secs:.1}s; steps (expanded, clear, kept):",
        rep.finishes.len()
    );
    for (i, s) in rep.steps.iter().enumerate() {
        if i % 3 == 0 {
            let t = (i + 1) * o.hold;
            let mine = r.x.get(t).map_or(f64::NAN, |x| score(x, 0));
            let [lo, hi] = rep.scores[i];
            // the kept state nearest the 527's, in position and in velocity
            let near = r.x.get(t).map_or((f64::NAN, f64::NAN), |rx| {
                rep.kept[i]
                    .iter()
                    .map(|x| {
                        let dp = (0..3).map(|j| (x[j] - rx[j]).powi(2)).sum::<f64>().sqrt();
                        let dv = (3..6).map(|j| (x[j] - rx[j]).powi(2)).sum::<f64>().sqrt();
                        (dp + 10.0 * dv, dp, dv)
                    })
                    .min_by(|a, b| a.0.total_cmp(&b.0))
                    .map_or((f64::NAN, f64::NAN), |m| (m.1, m.2))
            });
            println!(
                "  t{t:3} classes: {} among children, {} kept",
                rep.classes[i][0], rep.classes[i][1]
            );
            println!(
                "  t{t:3} nearest the 527: {:.2} blocks, {:.3} b/t",
                near.0, near.1
            );
            println!(
                "  t{t:3} {s:?}  kept scores {:.1}..{:.1} (+t {:.1}..{:.1}); the 527's {:.1} (+t {:.1})",
                lo,
                hi,
                lo + t as f64,
                hi + t as f64,
                mine,
                mine + t as f64
            );
        }
    }
    // the polish's price on rotation (`price`), as the 527 was finished with (0.3): its smoothness is mostly
    // this price's, not the seed's
    // `price A,B,...`: a schedule, each solve from the last's plan. why? a high price first irons out the seed's
    // bumps, which a low one alone keeps (the solve is local)
    let prices: Vec<f64> = args
        .iter()
        .position(|a| a == "price")
        .map_or(vec![0.0], |i| {
            args[i + 1]
                .split(',')
                .map(|v| v.parse().expect("price A,B,..."))
                .collect()
        });
    let fade = !args.iter().any(|a| a == "nofade");
    let rate_at = |w: f64| Rate {
        from: Some([r.yaw.to_radians(), r.pitch.to_radians()]),
        fade,
        ..Rate::new(w, get("pdelta", DELTA))
    };
    let gate_problem = |walls, x0, cap| {
        let mut pb = gate_problem(walls, x0, cap);
        pb.opts.rate = rate_at(*prices.last().unwrap());
        pb
    };
    // the schedule's solves; the last is `pb`'s own price
    let polish = |pb: &Problem, u: &[U]| {
        let mut u = u.to_vec();
        for &w in &prices[..prices.len() - 1] {
            let mut q = pb.clone();
            q.opts.rate = rate_at(w);
            u = q.solve(&u).plan.u;
        }
        pb.solve(&u)
    };
    // the reference, polished the same way, for the comparison
    let pb_ref = gate_problem(&walls, r.x[0], 200);
    let end = r.x.iter().position(|x| x[1] < 152.0).unwrap();
    let ref_sol = polish(&pb_ref, &r.u[..end + 2]);
    let ref_val = pb_ref.value(&ref_sol.plan.x);
    println!("the 527's controls polished: {ref_val:.3}");
    // the best finishes that differ: each at least `sep` blocks from every one picked before it
    let n_pol = get("polish", 24.0) as usize;
    let mut picked: Vec<usize> = Vec::new();
    for (i, fin) in rep.finishes.iter().enumerate() {
        if picked.len() >= n_pol {
            break;
        }
        if picked
            .iter()
            .all(|&j| apart(&fin.x, &rep.finishes[j].x) > 2.0)
        {
            picked.push(i);
        }
    }
    let flights: Vec<Flown> = picked
        .par_iter()
        .map(|&i| {
            let fin = &rep.finishes[i];
            let pb = gate_problem(&walls, r.x[0], fin.u.len() + 40);
            let sol = polish(&pb, &fin.u);
            let loose = Problem {
                opts: Opts {
                    margin: MARGIN - LOOSE,
                    ..pb.opts.clone()
                },
                ..pb.clone()
            };
            let feasible = loose.feasible(&sol.plan);
            let looks = |u: &[U], x: &[X]| {
                let mut near = r.yaw;
                u.iter()
                    .zip(x)
                    .map(|(u, x)| {
                        let (inp, yaw) = etas::solve::ddp::input_at(x, u, near);
                        near = yaw;
                        [yaw, inp.pitch as f64]
                    })
                    .collect()
            };
            let look = looks(&sol.plan.u, &sol.plan.x);
            let binds = sol
                .plan
                .x
                .iter()
                .zip(&sol.plan.u)
                .enumerate()
                .filter_map(|(t, (x, u))| {
                    let (_, corners) = etas::solve::ddp::step(&Generic::default(), x, *u);
                    corners
                        .windows(2)
                        .map(|l| walls.clearance(l[0], l[1]))
                        .filter(|c| c.0 < MARGIN + 0.05)
                        .min_by(|a, b| a.0.total_cmp(&b.0))
                        .and_then(|c| c.1.map(|b| (t, b)))
                })
                .collect();
            let beam_look = looks(&fin.u, &fin.x);
            Flown {
                beam: fin.value,
                polished: Some(pb.value(&sol.plan.x)),
                feasible,
                path: path(&fin.x),
                polished_path: path(&sol.plan.x),
                look,
                binds,
                beam_look,
                prims: fin
                    .prims
                    .iter()
                    .map(|&k| {
                        let p = o.prims[k as usize];
                        (p.rate, p.pitch, p.rel)
                    })
                    .collect(),
            }
        })
        .collect();
    let fin_classes: std::collections::HashSet<u64> =
        rep.finishes.iter().map(|f| f.class).collect();
    println!("finishes: {} classes", fin_classes.len());
    for (k, fl) in flights.iter().enumerate() {
        println!(
            "  #{k:2}: beam {:7.2}  polished {:7.2} {}",
            fl.beam,
            fl.polished.unwrap(),
            if fl.feasible { "" } else { "INFEASIBLE" }
        );
    }
    let out = Out {
        args: args.to_vec(),
        reference: ref_val,
        reference_path: path(&ref_sol.plan.x),
        finishes: rep.finishes.len(),
        steps: rep.steps,
        kept: rep
            .kept
            .into_iter()
            .map(|k| k.into_iter().take(400).collect())
            .collect(),
        hold: o.hold,
        seconds: secs,
        flights,
    };
    std::fs::create_dir_all(dir.join("runs/beam")).map_err(|e| e.to_string())?;
    let p = dir.join(format!("runs/beam/{name}.json"));
    std::fs::write(&p, serde_json::to_string(&out).map_err(|e| e.to_string())?)
        .map_err(|e| e.to_string())?;
    println!("wrote {}", p.display());
    Ok(())
}

fn main() -> Result<(), String> {
    let dir = Path::new(env!("CARGO_MANIFEST_DIR"));
    let (course, world): (Course, World) = Course::load(dir)?;
    let args: Vec<String> = std::env::args().skip(1).collect();
    match args.first().map(|a| a.as_str()) {
        Some("field") => along(dir, &world),
        Some("run") => run(dir, &world, &args[1..]),
        Some("full") => full::run(dir, &course, &world, &args[1..]),
        Some("libtest") => lib::libtest(dir, &args[1..]),
        Some("routes") => list_routes(dir, &world, &args[1..]),
        Some("taut") => list_taut(dir, &world, &args[1..]),
        Some("between") => between(dir, &world, &args[1..]),
        p => Err(format!("{p:?}?")),
    }
}
