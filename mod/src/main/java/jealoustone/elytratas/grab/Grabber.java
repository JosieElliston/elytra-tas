package jealoustone.elytratas.grab;

import com.mojang.brigadier.ParseResults;
import com.mojang.brigadier.suggestion.Suggestion;
import com.mojang.brigadier.suggestion.Suggestions;
import jealoustone.elytratas.netlog.NetLog;
import jealoustone.elytratas.play.Playback;
import net.minecraft.client.Minecraft;
import net.minecraft.client.gui.screens.inventory.AbstractContainerScreen;
import net.minecraft.client.multiplayer.ClientPacketListener;
import net.minecraft.client.multiplayer.ClientSuggestionProvider;
import net.minecraft.client.player.AbstractClientPlayer;
import net.minecraft.client.player.LocalPlayer;
import net.minecraft.network.chat.ClickEvent;
import net.minecraft.network.chat.Component;
import net.minecraft.world.InteractionHand;
import net.minecraft.world.inventory.AbstractContainerMenu;
import net.minecraft.world.inventory.ContainerInput;
import net.minecraft.world.inventory.Slot;
import net.minecraft.world.item.ItemStack;

import java.io.IOException;
import java.nio.charset.StandardCharsets;
import java.nio.file.Files;
import java.nio.file.Path;
import java.nio.file.StandardOpenOption;
import java.time.OffsetDateTime;
import java.util.ArrayDeque;
import java.util.ArrayList;
import java.util.Deque;
import java.util.List;
import java.util.concurrent.CompletableFuture;
import java.util.regex.Matcher;
import java.util.regex.Pattern;

/**
 * {@code /etas grab}: watches EMC's leaderboard replays so Flashback records them, staying near
 * the replay's player with the viewer's Teleport item so the client loads the chunks along the
 * route. See docs/grab.md. Client thread only.
 *
 * <p>For each course: {@code /emcreplay list byCourse NAME}, read the listed replays and their
 * {@code /emcreplay viewname ID} click commands, then for each replay not already finished in
 * {@code <profile>/elytra-tas/grabs/index.tsv}: view it, keep it playing, teleport to its player
 * whenever it is out of sight or far away, and wait for "[Replay] Replay finished." and the hub.
 * The outcome of each replay is appended to the index.
 */
public final class Grabber {
    static final Pattern LIST_HEADER = Pattern.compile("^Top replays for (.+):$");
    static final Pattern LIST_ENTRY = Pattern.compile("^#(\\d+) (\\S+)\\s+([0-9.]+)s\\s+(.+)$");
    static final Pattern VIEW_COMMAND = Pattern.compile("^/?emcreplay viewname (\\S+)$");
    static final Pattern VIEW_ANYWHERE = Pattern.compile("emcreplay viewname ([A-Za-z0-9_]+)");
    static final Pattern HUD = Pattern.compile("^(Playing|Paused)\\s+(\\d+):(\\d+)(?:\\.\\d+)?\\s*/\\s*(\\d+):(\\d+)");
    static final String FINISHED = "[Replay] Replay finished.";
    static final String HUB_ITEM = "Gamemode Selector";
    static final String TELEPORT_ITEM = "Teleport", RESUME_ITEM = "Resume", LEAVE_ITEM = "Leave replay";
    static final String LIST_PREFIX = "emcreplay list byCourse ";

    /** Ticks with no new list line before a list counts as complete, and the most to wait for its header. */
    private static final int LIST_QUIET = 40, LIST_TIMEOUT = 400;
    /** Ticks to wait for "Playing replay" after viewname. */
    private static final int VIEW_TIMEOUT = 400;
    /** Ticks between teleports: when the player is out of sight, and when it is in sight but far. */
    private static final int TP_UNSEEN = 20, TP_FAR = 10;
    /** Horizontal distance (blocks) past which an in-sight player is "far". why 24? chunks load around us, and the
     * server's view distance on EMC is several chunks, so staying this close covers the route with margin. */
    private static final double FAR = 24;
    /** Paused ticks before using Resume, and ticks between Leave-replay uses after the finish. */
    private static final int PAUSED_RESUME = 40, LEAVE_RETRY = 200, LEAVE_USES = 3;
    /** Ticks at the hub before a viewing counts as over: after the finish, and without one (kicked out). */
    private static final int HUB_DONE = 5, HUB_LEFT = 40;
    /** Ticks between replays. */
    private static final int GAP = 40;

    enum Phase { IDLE, COURSES, LIST, VIEW, WATCH, LEAVE, GAP }

    record Entry(String id, String course, int rank, String player, String seconds, String listed) {
    }

    private static Phase phase = Phase.IDLE;
    private static String stopReason = "";
    private static final Deque<String> courses = new ArrayDeque<>();
    private static final Deque<Entry> todo = new ArrayDeque<>();
    private static CompletableFuture<Suggestions> courseNames;
    private static int wait;

    // list state
    private static String listCourse;
    private static String listHeader;
    private static int listQuiet;
    private static final List<Entry> listed = new ArrayList<>();

    // viewing state
    private static Entry current;
    private static String started;
    private static boolean playingSeen, finished, paused;
    private static int sinceTp, teleports, npcTicks, pausedTicks, hubTicks, leaveUses, watchTicks, hudTotal;
    private static int done, skipped, failed;

    private Grabber() {
    }

    public static boolean active() {
        return phase != Phase.IDLE;
    }

    public static Path dir(Minecraft mc) {
        return mc.gameDirectory.toPath().resolve("elytra-tas").resolve("grabs");
    }

    /** Starts grabbing the named courses, or every course tab completion lists when {@code names} is null. Null on success, else why not. */
    public static String start(Minecraft mc, List<String> names) {
        if (phase != Phase.IDLE) return "already grabbing (/etas grab stop)";
        if (Playback.active()) return "a plan is playing (/etas stop)";
        LocalPlayer p = mc.player;
        if (p == null || mc.gameMode == null || mc.getConnection() == null) return "not in a world";
        String user = mc.getUser().getName();
        // why? it uses items and teleports, so it takes player actions (AGENTS.md)
        if (!Playback.ALT.equals(user)) return "refusing to drive " + user + ": grabbing only drives " + Playback.ALT + " (AGENTS.md)";
        if (mc.getSingleplayerServer() != null) return "grabbing is for EMC, not singleplayer";
        String rec = flashbackState();
        if (rec != null) return rec;
        try {
            Files.createDirectories(dir(mc));
        } catch (IOException e) {
            return "can't make " + dir(mc) + ": " + e;
        }
        courses.clear();
        todo.clear();
        done = skipped = failed = 0;
        stopReason = "";
        if (names == null) {
            courseNames = suggest(mc.getConnection(), LIST_PREFIX);
            if (courseNames == null) return "the server's command tree has no " + LIST_PREFIX.strip();
            phase = Phase.COURSES;
            wait = 0;
            say("asking the server for course names");
        } else {
            courses.addAll(names);
            nextCourse(mc);
        }
        NetLog.playback("grab", "state=on", "courses=" + (names == null ? "all" : String.join("|", names)));
        return null;
    }

    public static void stop(String reason) {
        if (phase == Phase.IDLE) return;
        if (current != null) record(Minecraft.getInstance(), "stopped: " + reason);
        phase = Phase.IDLE;
        stopReason = reason;
        courses.clear();
        todo.clear();
        current = null;
        courseNames = null;
        NetLog.playback("grab", "state=off", "reason=" + reason);
        say("stopped: " + reason + ". " + done + " watched, " + skipped + " already had, " + failed + " failed.");
    }

    public static String status() {
        if (phase == Phase.IDLE) return "etas grab: idle" + (stopReason.isEmpty() ? "" : " (last stop: " + stopReason + ")");
        StringBuilder s = new StringBuilder("etas grab: " + phase.name().toLowerCase());
        if (listCourse != null && (phase == Phase.LIST)) s.append(" ").append(listCourse);
        if (current != null) {
            s.append(" ").append(current.id).append(String.format(" (%s #%d %s %ss)", current.course, current.rank, current.player, current.seconds));
            s.append(String.format("; player seen %d ticks, %d teleports", npcTicks, teleports));
        }
        s.append(String.format("; %d watched, %d already had, %d failed; %d replays and %d courses left", done, skipped, failed,
                todo.size(), courses.size()));
        return s.toString();
    }

    /** Course names as tab completion lists them, for {@code /etas grab courses}. */
    public static CompletableFuture<Suggestions> courseNames(Minecraft mc) {
        return mc.getConnection() == null ? null : suggest(mc.getConnection(), LIST_PREFIX);
    }

    /** The completion the chat screen would show for {@code text}, asking the server where the tree says to. */
    static CompletableFuture<Suggestions> suggest(ClientPacketListener connection, String text) {
        ParseResults<ClientSuggestionProvider> parse = connection.getCommands().parse(text, connection.getSuggestionsProvider());
        if (parse.getContext().getNodes().isEmpty()) return null;
        return connection.getCommands().getCompletionSuggestions(parse);
    }

    /** Null if Flashback is recording, else why the grab would be wasted. Flashback is optional, so by reflection. */
    static String flashbackState() {
        try {
            Object recorder = Class.forName("com.moulberry.flashback.Flashback").getField("RECORDER").get(null);
            if (recorder == null) return "Flashback isn't recording; start a recording first";
            if ((boolean) recorder.getClass().getMethod("isPaused").invoke(recorder)) return "Flashback's recording is paused";
            return null;
        } catch (ReflectiveOperationException | ClassCastException e) {
            return "can't tell whether Flashback is recording (" + e + "); is it installed?";
        }
    }

    // --- chat -------------------------------------------------------------------------

    /** Every system chat and overlay line the client handled. */
    public static void serverMessage(Component message) {
        if (phase == Phase.IDLE) return;
        String plain = message.getString().strip();
        Minecraft mc = Minecraft.getInstance();
        if (phase == Phase.LIST) {
            Matcher h = LIST_HEADER.matcher(plain);
            if (h.matches()) {
                listHeader = h.group(1);
                listQuiet = 0;
                return;
            }
            Matcher e = LIST_ENTRY.matcher(plain);
            if (listHeader != null && e.matches()) {
                String id = clickCommand(message);
                if (id == null) {
                    NetLog.LOGGER.warn("etas grab: list line without a viewname click: {}", plain);
                    return;
                }
                listed.add(new Entry(id, listHeader, Integer.parseInt(e.group(1)), e.group(2), e.group(3), e.group(4).strip()));
                listQuiet = 0;
            }
            return;
        }
        if (current == null) return;
        if (plain.equals("Playing replay: " + current.id)) {
            playingSeen = true;
            if (phase == Phase.VIEW) beginWatch(mc);
            return;
        }
        if (plain.equals(FINISHED)) {
            finished = true;
            return;
        }
        Matcher hud = HUD.matcher(plain);
        if (hud.find()) {
            paused = hud.group(1).equals("Paused");
            hudTotal = Integer.parseInt(hud.group(4)) * 60 + Integer.parseInt(hud.group(5));
        }
    }

    /** The replay id in a list line's {@code /emcreplay viewname ID} click event, or null. */
    static String clickCommand(Component message) {
        String[] found = {null};
        message.visit((style, text) -> {
            if (found[0] == null && style.getClickEvent() instanceof ClickEvent.RunCommand(String command)) {
                Matcher m = VIEW_COMMAND.matcher(command.strip());
                if (m.matches()) found[0] = m.group(1);
            }
            return java.util.Optional.empty();
        }, net.minecraft.network.chat.Style.EMPTY);
        if (found[0] != null) return found[0];
        // why? the click could be some other kind of event; the old minescript grabber matched the component's text form
        Matcher m = VIEW_ANYWHERE.matcher(message.toString());
        return m.find() ? m.group(1) : null;
    }

    // --- per tick ---------------------------------------------------------------------

    /** START_CLIENT_TICK. */
    public static void tick(Minecraft mc) {
        if (phase == Phase.IDLE) return;
        try {
            // why? grabbing isn't input, so inactivityFpsLimit=afk would cap frames and slow chunk loading
            mc.getFramerateLimitTracker().onInputReceived();
            if (mc.player == null || mc.getConnection() == null) return;
            switch (phase) {
                case COURSES -> tickCourses(mc);
                case LIST -> tickList(mc);
                case VIEW -> {
                    if (++wait > VIEW_TIMEOUT) finishReplay(mc, "no \"Playing replay\" after viewname");
                }
                case WATCH -> tickWatch(mc);
                case LEAVE -> tickLeave(mc);
                case GAP -> {
                    if (++wait >= GAP) nextReplay(mc);
                }
                default -> {
                }
            }
        } catch (RuntimeException e) {
            NetLog.LOGGER.error("elytra-tas: grab failed", e);
            stop("error: " + e);
        }
    }

    private static void tickCourses(Minecraft mc) {
        if (!courseNames.isDone()) {
            if (++wait > VIEW_TIMEOUT) stop("no course names from tab completion");
            return;
        }
        Suggestions s = courseNames.getNow(null);
        courseNames = null;
        if (s == null || s.isEmpty()) {
            stop("tab completion listed no courses");
            return;
        }
        for (Suggestion x : s.getList()) courses.add(x.getText());
        say(courses.size() + " courses: " + String.join(", ", courses));
        NetLog.playback("grab", "courses=" + String.join("|", courses));
        nextCourse(mc);
    }

    private static void nextCourse(Minecraft mc) {
        String name = courses.poll();
        if (name == null) {
            stop("done");
            return;
        }
        listCourse = name;
        listHeader = null;
        listed.clear();
        listQuiet = 0;
        wait = 0;
        phase = Phase.LIST;
        mc.getConnection().sendCommand(LIST_PREFIX + name);
    }

    private static void tickList(Minecraft mc) {
        wait++;
        if (listHeader == null) {
            if (wait > LIST_TIMEOUT) {
                say("no list for " + listCourse + "; skipping it");
                nextCourse(mc);
            }
            return;
        }
        if (++listQuiet < LIST_QUIET) return;
        java.util.Set<String> have = Index.finished(dir(mc));
        int fresh = 0;
        for (Entry e : listed) {
            if (have.contains(e.id)) {
                skipped++;
            } else {
                todo.add(e);
                fresh++;
            }
        }
        say(listHeader + ": " + listed.size() + " listed, " + fresh + " to watch");
        NetLog.playback("grab", "list=" + listHeader, "listed=" + listed.size(), "new=" + fresh);
        nextReplay(mc);
    }

    private static void nextReplay(Minecraft mc) {
        current = todo.poll();
        if (current == null) {
            nextCourse(mc);
            return;
        }
        started = OffsetDateTime.now().toString();
        playingSeen = finished = paused = false;
        sinceTp = teleports = npcTicks = pausedTicks = hubTicks = leaveUses = watchTicks = hudTotal = 0;
        wait = 0;
        phase = Phase.VIEW;
        NetLog.playback("grab", "view=" + current.id, "course=" + current.course, "rank=" + current.rank,
                "player=" + current.player, "seconds=" + current.seconds);
        say("watching " + current.course + " #" + current.rank + " " + current.player + " " + current.seconds + "s");
        mc.getConnection().sendCommand("emcreplay viewname " + current.id);
    }

    private static void beginWatch(Minecraft mc) {
        phase = Phase.WATCH;
        sinceTp = TP_UNSEEN; // teleport as soon as the player is out of sight
    }

    private static void tickWatch(Minecraft mc) {
        LocalPlayer me = mc.player;
        watchTicks++;
        sinceTp++;
        if (atHub(me)) {
            hubTicks++;
            if (finished && hubTicks >= HUB_DONE) {
                finishReplay(mc, "finished");
                return;
            }
            if (!finished && hubTicks >= HUB_LEFT) {
                finishReplay(mc, "back at the hub before the finish");
                return;
            }
            return;
        }
        hubTicks = 0;
        // why the cap? a replay that never says it finished shouldn't hold the queue forever
        int limit = (int) (20 * (parseSeconds(current.seconds) + Math.max(hudTotal, 0))) + 2400;
        if (watchTicks > limit) {
            finishReplay(mc, "no finish after " + watchTicks + " ticks");
            return;
        }
        if (finished) {
            phase = Phase.LEAVE;
            wait = 0;
            return;
        }
        pausedTicks = paused ? pausedTicks + 1 : 0;
        if (pausedTicks >= PAUSED_RESUME) {
            pausedTicks = 0;
            if (!useNamed(mc, RESUME_ITEM)) NetLog.LOGGER.warn("etas grab: paused, and no {} item", RESUME_ITEM);
        }
        if (mc.gui.screen() instanceof AbstractContainerScreen<?> screen) {
            clickPlayer(mc, screen.getMenu());
            return;
        }
        AbstractClientPlayer npc = findPlayer(mc, current.player);
        if (npc != null) npcTicks++;
        double far = npc == null ? Double.POSITIVE_INFINITY : Math.hypot(npc.getX() - me.getX(), npc.getZ() - me.getZ());
        if ((npc == null && sinceTp >= TP_UNSEEN) || (far > FAR && sinceTp >= TP_FAR)) {
            if (useNamed(mc, TELEPORT_ITEM)) {
                teleports++;
                sinceTp = 0;
            } else if (sinceTp >= TP_UNSEEN) {
                NetLog.LOGGER.warn("etas grab: no {} item in the hotbar", TELEPORT_ITEM);
                sinceTp = 0;
            }
        }
    }

    private static void tickLeave(Minecraft mc) {
        if (atHub(mc.player)) {
            if (++hubTicks >= HUB_DONE) finishReplay(mc, "finished");
            return;
        }
        hubTicks = 0;
        if (++wait % LEAVE_RETRY == 0) {
            if (leaveUses++ >= LEAVE_USES) {
                String id = current.id;
                record(mc, "finished, but couldn't leave the replay");
                current = null;
                stop("couldn't leave the replay of " + id);
                return;
            }
            useNamed(mc, LEAVE_ITEM);
        }
    }

    private static void finishReplay(Minecraft mc, String outcome) {
        record(mc, outcome);
        if (outcome.equals("finished")) done++;
        else failed++;
        current = null;
        phase = Phase.GAP;
        wait = 0;
    }

    private static void record(Minecraft mc, String outcome) {
        Entry e = current;
        NetLog.playback("grab", "done=" + e.id, "outcome=" + outcome, "npc_ticks=" + npcTicks, "teleports=" + teleports);
        if (!outcome.equals("finished")) say(e.id + ": " + outcome);
        Index.append(dir(mc), new Index.Row(e.id, e.course, e.rank, e.player, e.seconds, e.listed, outcome, started,
                OffsetDateTime.now().toString(), npcTicks, teleports, mc.getUser().getName()));
    }

    // --- the viewer's items -------------------------------------------------------------

    static boolean atHub(LocalPlayer p) {
        return name(p.getInventory().getItem(0)).contains(HUB_ITEM) && Minecraft.getInstance().getCameraEntity() == p;
    }

    /** Selects the hotbar item whose name contains {@code label} and uses it; false if there's none. */
    static boolean useNamed(Minecraft mc, String label) {
        LocalPlayer p = mc.player;
        for (int slot = 0; slot < 9; slot++) {
            if (name(p.getInventory().getItem(slot)).contains(label)) {
                p.getInventory().setSelectedSlot(slot);
                mc.gameMode.useItem(p, InteractionHand.MAIN_HAND);
                return true;
            }
        }
        return false;
    }

    /** If Teleport opened a menu of players, click the replay's player in it; else close it. */
    private static void clickPlayer(Minecraft mc, AbstractContainerMenu menu) {
        for (Slot s : menu.slots) {
            if (s.container == mc.player.getInventory()) continue;
            if (name(s.getItem()).contains(current.player)) {
                mc.gameMode.handleContainerInput(menu.containerId, s.index, 0, ContainerInput.PICKUP, mc.player);
                NetLog.playback("grab", "menu_click=" + s.index);
                mc.player.closeContainer();
                return;
            }
        }
        NetLog.LOGGER.warn("etas grab: a menu opened without {} in it; closing it", current.player);
        mc.player.closeContainer();
    }

    static AbstractClientPlayer findPlayer(Minecraft mc, String name) {
        AbstractClientPlayer best = null;
        double bestD = Double.POSITIVE_INFINITY;
        for (AbstractClientPlayer q : mc.level.players()) {
            if (q == mc.player || !q.getName().getString().equals(name)) continue;
            double d = q.distanceToSqr(mc.player);
            if (d < bestD) {
                best = q;
                bestD = d;
            }
        }
        return best;
    }

    static String name(ItemStack stack) {
        return stack == null || stack.isEmpty() ? "" : stack.getHoverName().getString();
    }

    private static double parseSeconds(String s) {
        try {
            return Double.parseDouble(s);
        } catch (NumberFormatException e) {
            return 120;
        }
    }

    private static void say(String text) {
        Minecraft mc = Minecraft.getInstance();
        if (mc.player != null) mc.player.sendSystemMessage(Component.literal("etas grab: " + text));
        NetLog.LOGGER.info("etas grab: {}", text);
    }

    /** {@code grabs/index.tsv}: one row per viewing, appended; a replay counts as had once a row says finished. */
    static final class Index {
        static final String HEADER = "replay_id\tcourse\trank\tplayer\tseconds\tlisted\toutcome\tstarted\tended\tnpc_ticks\tteleports\taccount";

        record Row(String id, String course, int rank, String player, String seconds, String listed, String outcome,
                   String started, String ended, int npcTicks, int teleports, String account) {
            String line() {
                return String.join("\t", clean(id), clean(course), Integer.toString(rank), clean(player), clean(seconds),
                        clean(listed), clean(outcome), started, ended, Integer.toString(npcTicks), Integer.toString(teleports),
                        clean(account));
            }

            private static String clean(String s) {
                return s.replace('\t', ' ').replace('\n', ' ');
            }
        }

        static java.util.Set<String> finished(Path dir) {
            java.util.Set<String> out = new java.util.HashSet<>();
            Path f = dir.resolve("index.tsv");
            if (!Files.isRegularFile(f)) return out;
            try {
                for (String line : Files.readAllLines(f, StandardCharsets.UTF_8)) {
                    String[] c = line.split("\t", -1);
                    if (c.length > 6 && c[6].equals("finished")) out.add(c[0]);
                }
            } catch (IOException e) {
                NetLog.LOGGER.error("elytra-tas: can't read the grab index", e);
            }
            return out;
        }

        static void append(Path dir, Row row) {
            Path f = dir.resolve("index.tsv");
            try {
                if (!Files.isRegularFile(f)) Files.writeString(f, HEADER + "\n", StandardCharsets.UTF_8);
                Files.writeString(f, row.line() + "\n", StandardCharsets.UTF_8, StandardOpenOption.APPEND);
            } catch (IOException e) {
                NetLog.LOGGER.error("elytra-tas: can't write the grab index", e);
            }
        }
    }
}
