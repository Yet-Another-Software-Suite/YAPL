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
 * Unified WPILib 2027 Commands v3 registry for named mechanism commands.
 *
 * <p>Register each mechanism action once via {@link #register(String, Supplier)}, then bind all
 * registered commands to external path generators, external polyline planners, external trajectory generators, or YAPL's {@link YaplEventTracker} via {@link
 * #fireTriggered(YaplEventTracker, double, double, double, Pose2d, Consumer)}.
 */
public final class YaplNamedCommands {

  private static final YaplEventRegistry<Command> GLOBAL = new YaplEventRegistry<>();

  private YaplNamedCommands() {}

  /** Registers a named Commands v3 factory once for use across YAPL and external pathers. */
  public static void register(String name, Supplier<Command> commandFactory) {
    GLOBAL.register(name, commandFactory);
  }

  /** Creates a fresh command for {@code name}, if registered. */
  public static Optional<Command> create(String name) {
    return GLOBAL.create(name);
  }

  /** Exports all registered commands to external path generators's {@code NamedCommands::registerCommand}. */
  public static int bindAllToexternal path generators(BiConsumer<String, Command> pathPlannerRegistrar) {
    return GLOBAL.bindAllTo(pathPlannerRegistrar);
  }

  /** Exports all registered commands to external polyline planners's {@code FollowPath::registerEventTrigger}. */
  public static int bindAllToexternal polyline planners(BiConsumer<String, Command> externalRegistrar) {
    return GLOBAL.bindAllTo(externalRegistrar);
  }

  /** Exports all registered commands to external trajectory generators's {@code autoFactory::bind}. */
  public static int bindAllToexternal trajectory generators(BiConsumer<String, Command> externalRegistrar) {
    return GLOBAL.bindAllTo(externalRegistrar);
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
