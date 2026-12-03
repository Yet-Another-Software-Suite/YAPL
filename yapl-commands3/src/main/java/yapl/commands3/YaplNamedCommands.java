// Copyright (c) 2026 Nathan Moe / Yet Another Pathing Library
// SPDX-License-Identifier: LGPL-3.0-or-later

package yapl.commands3;

import java.util.Objects;
import java.util.Optional;
import java.util.function.BiConsumer;
import java.util.function.Consumer;
import java.util.function.Supplier;
import org.wpilib.command3.Command;
import org.wpilib.math.geometry.Pose2d;
import yapl.core.events.YaplEventRegistry;
import yapl.core.events.YaplEventTracker;

/**
 * Unified WPILib 2027 Commands v3 registry for named mechanism commands in standalone YAPL.
 *
 * <p>Register each mechanism action once via {@link #register(String, Supplier)}, then dispatch
 * triggered events with {@link #fireTriggered(YaplEventTracker, double, double, double, Pose2d,
 * Consumer)} or export registered entries via {@link #bindAllTo(BiConsumer)}.
 */
public final class YaplNamedCommands {

  private static final YaplEventRegistry<Command> GLOBAL = new YaplEventRegistry<>();

  private YaplNamedCommands() {}

  /** Registers a named Commands v3 factory once for use across YAPL paths. */
  public static void register(String name, Supplier<Command> commandFactory) {
    GLOBAL.register(name, commandFactory);
  }

  /** Creates a fresh command for {@code name}, if registered. */
  public static Optional<Command> create(String name) {
    return GLOBAL.create(name);
  }

  /** Exports all registered named commands to a generic {@code (name, command)} consumer. */
  public static int bindAllTo(BiConsumer<String, Command> registrar) {
    return GLOBAL.bindAllTo(registrar);
  }

  /** Clears all globally registered commands (useful between unit tests). */
  public static void clear() {
    GLOBAL.clear();
  }

  /**
   * Evaluates {@code tracker} for the current tick and passes every newly triggered registered
   * command to {@code runner} (for example {@code coroutine::fork} or a scheduler).
   *
   * @return number of newly triggered commands dispatched
   */
  public static int fireTriggered(
      YaplEventTracker tracker,
      double progressRatio,
      double remainingDistanceMeters,
      double elapsedSeconds,
      Pose2d currentPose,
      Consumer<Command> runner) {
    Objects.requireNonNull(tracker, "tracker must not be null");
    Objects.requireNonNull(runner, "runner must not be null");
    int[] dispatched = new int[1];
    tracker.update(
        progressRatio,
        remainingDistanceMeters,
        elapsedSeconds,
        currentPose,
        name ->
            create(name)
                .ifPresent(
                    cmd -> {
                      runner.accept(cmd);
                      dispatched[0]++;
                    }));
    return dispatched[0];
  }
}
