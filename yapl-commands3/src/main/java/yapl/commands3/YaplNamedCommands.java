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
 * registered commands to PathPlanner, BLine, Choreo, or YAPL's {@link YaplEventTracker} via {@link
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

  /** Exports all registered commands to PathPlanner's {@code NamedCommands::registerCommand}. */
  public static int bindAllToPathPlanner(BiConsumer<String, Command> pathPlannerRegistrar) {
    return GLOBAL.bindAllTo(pathPlannerRegistrar);
  }

  /** Exports all registered commands to BLine's {@code FollowPath::registerEventTrigger}. */
  public static int bindAllToBLine(BiConsumer<String, Command> blineRegistrar) {
    return GLOBAL.bindAllTo(blineRegistrar);
  }

  /** Exports all registered commands to Choreo's {@code autoFactory::bind}. */
  public static int bindAllToChoreo(BiConsumer<String, Command> choreoRegistrar) {
    return GLOBAL.bindAllTo(choreoRegistrar);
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
