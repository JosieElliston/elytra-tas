package jealoustone.elytratas.grab;

import com.mojang.brigadier.arguments.StringArgumentType;
import com.mojang.brigadier.builder.LiteralArgumentBuilder;
import com.mojang.brigadier.suggestion.Suggestion;
import com.mojang.brigadier.suggestion.Suggestions;
import net.fabricmc.fabric.api.client.command.v2.ClientCommands;
import net.fabricmc.fabric.api.client.command.v2.FabricClientCommandSource;
import net.minecraft.client.Minecraft;
import net.minecraft.network.chat.Component;

import java.util.List;
import java.util.concurrent.CompletableFuture;

/** {@code /etas grab all|course <name>|courses|status|stop}. */
public final class GrabCommand {
    private GrabCommand() {
    }

    public static LiteralArgumentBuilder<FabricClientCommandSource> node() {
        return ClientCommands.literal("grab")
                .executes(c -> {
                    c.getSource().sendFeedback(Component.literal("usage: /etas grab all | course <name> | courses | status | stop. "
                            + "Watches EMC leaderboard replays not yet in " + Grabber.dir(c.getSource().getClient()).resolve("index.tsv")
                            + " while Flashback records (docs/grab.md)"));
                    return 1;
                })
                .then(ClientCommands.literal("all").executes(c -> start(c.getSource(), null)))
                .then(ClientCommands.literal("course")
                        .then(ClientCommands.argument("name", StringArgumentType.greedyString())
                                .executes(c -> start(c.getSource(), List.of(StringArgumentType.getString(c, "name"))))))
                .then(ClientCommands.literal("courses").executes(c -> courses(c.getSource())))
                .then(ClientCommands.literal("status").executes(c -> {
                    c.getSource().sendFeedback(Component.literal(Grabber.status()));
                    return 1;
                }))
                .then(ClientCommands.literal("stop").executes(c -> {
                    if (!Grabber.active()) c.getSource().sendFeedback(Component.literal("etas grab: not grabbing"));
                    Grabber.stop("/etas grab stop");
                    return 1;
                }));
    }

    private static int start(FabricClientCommandSource src, List<String> names) {
        String refused = Grabber.start(src.getClient(), names);
        if (refused != null) {
            src.sendError(Component.literal("etas grab: " + refused));
            return 0;
        }
        return 1;
    }

    private static int courses(FabricClientCommandSource src) {
        Minecraft mc = src.getClient();
        CompletableFuture<Suggestions> f = Grabber.courseNames(mc);
        if (f == null) {
            src.sendError(Component.literal("etas grab: the server's command tree has no " + Grabber.LIST_PREFIX.strip()));
            return 0;
        }
        f.thenAccept(s -> mc.execute(() -> {
            if (mc.player == null) return;
            List<String> names = s.getList().stream().map(Suggestion::getText).toList();
            mc.player.sendSystemMessage(Component.literal("etas grab: " + names.size() + " courses: " + String.join(", ", names)));
        }));
        return 1;
    }
}
