# Ebounces: when a bounce keeps the glide

Gliding is client-side physics, keys are ignored, and only the server ends a glide
(`LivingEntity.updateFallFlying` is server-only). An ebounce keeps the glide ("perfect")
only if the server handles the landing move (onGround=1) and the jump move (onGround=0)
with no player `doTick` between them; the server handles packets between ticks and checks
onGround once per tick. But while it is behind schedule it runs a queued packet only once
the packet is over 3 ticks old (26.2 `MinecraftServer.shouldRun`), so after a long tick
the moves pile up and are handled together. Without lag both moves have to arrive in
one tick's gap: the landing just after a tick start (server wait just under 50 ms) and
the jump less than that later. Client ticks run at frame starts, so the two moves leave
up to a frame less than 50 ms apart. In the 2026-10-29 17:05 log, at server wait
~47 ms (set by a 68 ms outbound hold, see [tick-phase.md](tick-phase.md)), 9 of 148 bounces kept the glide,
8 of them with a flat round trip: 7 of the 53 whose moves left 45–48 ms apart, against
2 of the 97 at 49 ms or more. At server wait ~29 (17:17 log) none of 246 did. Every other perfect bounce
so far came with lag:
on EMC all 5 perfect bounces in 312 landings (logs of 2026-10-20 01:41–02:06) fell in or
beside server lag spikes (ticks of 91–725 ms), and the one singleplayer one in a client hitch that sent the two
moves 27 ms apart. In the 2026-10-29 16:32 log, 6 of 9 kept glides in 132 bounces came
during two freezes of the whole server (3.2 and 2.5 s: no set_health and no pongs), and
the other 3 next to `set_health` gaps of 100–140 ms. Their landings' server waits
(37–42 ms) were the same as the other bounces'. So most recorded runs lose the glide
somewhere; the extractor writes the server's glide-offs into the tape as `@server`
lines, and `etas verify` replays them.

![A normal bounce and the two ways a bounce comes out perfect](ebounce.svg)

## The in-place bounce: a jump that ends unglided

Open the elytra while falling from a plain jump, land, and keep jump held: the jump on
the landing tick still flies as a glide until the server's glide-off arrives, `g` ticks
after the landing tick (2 in singleplayer, 3–4 on EMC at ~65 ms, see
[tick-phase.md](tick-phase.md)). After that you are walking, not gliding, so WASD steers.
Glide ticks after the bounce: `g − 1`. Each is a tick of 0.02 gravity instead of 0.08,
and the switch back runs one tick's move without a velocity update first. Peak above the
floor, from `solver/crates/port/examples/inplace_bounce.rs` (port crate, 2026-12-06):

| g | plain jump | open just before landing | open at tick 2, best pitches |
|---|---|---|---|
| 1 | 1.252 | 1.252 | 1.252 |
| 2 | – | 1.507 | 1.521 |
| 3 | – | 1.741 | 1.771 |
| 4 | – | 1.950 | 1.997 |
| 5 | – | 2.153 | 2.210 |
| 6 | – | 2.339 | 2.414 |

- **Ping sets the height, opening early barely does.** Opening at tick 2 floats the
  first jump to landing at tick ~31 for +0.03–0.07, and drifts you 2–3 blocks. Opening
  on the landing tick drifts about 0.3 blocks.
- **The pitch is flat near the optimum.** Best per tick: 0 on the way down, about −12
  (up) after the bounce. One held pitch anywhere from −5 to −12 is within 0.01 of the
  best single pitch (−7 to −10).
- **Chaining bounces doesn't pay from a standstill.** Each extra bounce adds 0.03–0.1,
  takes ~1.8 s and carries you 10+ blocks.

With a run-up (W and sprint held throughout), the bounce jump is a sprint jump: +0.2
horizontal, which looking up turns into height. After 10 sprint ticks and 3
sprint-jumps the bounce starts at 0.43 b/t and peaks at 1.66 / 2.06 / 2.45 / 3.19 for
g = 2 / 3 / 4 / 6, about 12–17 blocks past the takeoff, leaving the glide at
0.51–0.58 b/t. Sprinting on the ground only, without the hops, gives 0.02–0.13 less.
Best pitches: 0 until landing, then about −40 held. −35 to −45 is within 0.01. Opening
just before landing costs 0.05–0.27 and shortens the trip to ~8 blocks. Chained sprint
bounces do build speed (0.43, 0.64, 0.77, 0.86, 0.90 b/t at bounces 1–5): at g = 4 the
peaks are 2.45, 2.88, 3.20, 3.45, 3.60, after 16, 42, 70, 105, 145 blocks. Later bounces
want the pitch nearly straight up: −89.9, not −90, where the lift term vanishes.
