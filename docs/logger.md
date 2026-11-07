# Network/tick logger: reading its logs, checking its mixins

The logger is part of the mod in `mod/`. It logs what Flashback can't: exact client tick
poses and keys, key presses and releases between ticks, every outbound packet, inbound packet
decode and handle times, socket read/write times, and in singleplayer the integrated server's
view (move packets processed, player ticks, glide ends). With the [undeploy](../../undeploy)
mod installed it also records that mod's decisions as `U` records, since the packets it
rewrites or makes up don't show what the client saw.

It writes one gzipped TSV per connection to `<profile>/elytra-tas/logs/`. It starts on joining
a server or world (config via Mod Menu, YACL), or with an unbound toggle key.

It only observes, apart from the pings and probes of `/etas phase` and the playback of `/etas
play`, so it may run on `lqmbda` too. Those go out only for whitelisted `user@server` pairs (Mod
Menu → Whitelist; `deftenvy@elytramc.net` by default, subdomains included, and singleplayer
always). why? they are packets a vanilla client wouldn't send.

The log format is `tools/netlog.py`'s docstring.

- **"On the wire" means the end of Netty's pipeline, not the network.** `W` is when a
  packet's final frame (compressed, encrypted) reaches the handler next to the socket;
  the `F` flush around it ends when the socket write returned, i.e. the bytes are in
  the kernel's send buffer. `R` is Netty's socket read. Kernel and network delay are
  not visible.
- **Mixins use `defaultRequire: 1`, so a broken injection crashes at launch.** why? a
  missing hook would otherwise give a log with silent holes. To check injections
  without launching the client, copy `mod/` to a scratch dir, move the mixin list from
  `client` to `mixins`, set `environment` to `*`, add a `main` entrypoint that calls
  `MixinEnvironment.getCurrentEnvironment().audit()` and halts, and `./gradlew
  runServer` (with `run/eula.txt`). `-Dmixin.debug.export=true` writes the mixed
  classes to `run/.mixin.out/`. This worked for 0.1.0 (2026-10-20 01:19 EDT).
