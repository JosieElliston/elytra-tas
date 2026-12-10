# A polished suffix can pin a better segment (suspected; small on academy, 2026-12-10)

**The worry:** a flight stitched from pieces optimized unevenly. A segment could still gain several ticks, but the
suffix after it is well polished and wrapped tightly around a corner. To take the segment's gain, the whole flight has
to arrive sooner, and so the suffix has to slide forward along its line. Under the game's L-shaped move (y first, then
the larger horizontal axis, then the smaller), a tick's corners land somewhere new whenever ticks slide along the line.
A flight clear at one sub-tick phase can hit at another. So the suffix can't slide a fraction of a tick and stay clear.
It has to back off the corner first. A seam or polish then moves the whole flight at the pace of its tightest part,
not its loosest. The same pattern can show up anywhere a solve joins a new piece onto a polished one.

**What it looks like:** a seam that reaches the target state almost exactly but clips a wall. On academy's rejoin seams
(`beam full ... seg`), the nearest misses had goal cost 1e-4 to 1e-11 and clearance -0.1 to -0.5 (2026-12-08). It also
shows as seams that land only at small shifts: a segment that reads several ticks better whose seam lands at +0 to +2.

**How to test it:** solve the seams and polishes under chords instead of the L (`beam full ... seg N relax xz|xyz`, from
commit be68cd1; `ghost::relaxed_move`). A chord barely moves when ticks slide, so if lock-in is what stops the
seams, they should land at bigger shifts under chords. Chord flights don't fly; carrying one back to the L is a
separate step (`secant`, `pure ... homotopy|prefix`).

**What it showed on academy** (2026-12-10; 40 rounds of `seg paths 16` from libA, 10 seeds each, cluster; the
seams of all the rounds pooled):

| collision | seams landed | mean shift | shift +3 or more | shift +6 or more | best after 40 rounds |
|---|---|---|---|---|---|
| L | 1639 | -0.04 | 11.8% | 2.1% | 313.54 (from 326.98) |
| chords, `xz` | 1520 | +0.11 | 14.7% | 3.2% | 313.87 (from 324.46) |
| chords, `xyz` | 1520 | +0.42 | 16.5% | 4.0% | 315.19 (from 324.05) |

Chords move the shifts by under half a tick on average. The library also gained less under chords. So on academy,
lock-in is not what limits these seams. Chords did let the starting library's polish find 2.4 ticks on its best
flight, but 11 of its 27 flights couldn't be made to clear by chords, and the 527 itself polishes 0.26 ticks worse
under them (305.76 against 305.50). Its line leans on the L.
