// Copyright (c) 2026 Nathan Moe / Yet Another Pathing Library
// SPDX-License-Identifier: LGPL-3.0-or-later

package yapl.commands3;

import java.util.List;
import java.util.Objects;
import java.util.Optional;
import java.util.function.BiConsumer;
import java.util.function.Supplier;
import org.wpilib.command3.Command;
import org.wpilib.math.geometry.Pose2d;
import yapl.core.YaplMotionController;
import yapl.core.events.YaplEventRegistry;
import yapl.core.events.YaplEventTracker;
import yapl.core.events.YaplPathEvent;

/**
 * Unified WPILib 2027 Commands v3 registry for named mechanism commands.
 *
 * <p>Register each mechanism action once via {@link #register(String, Supplier)}, then bind all
 * registered commands to PathPlanner, BLine, Choreo, or YAPL's own {@link
 * #pathfindWithEvents(YaplMotionController, Pose2d, List)} helper.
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
   * Drives to {@code blueGoalPose} with YAPL while firing any {@link YaplPathEvent} markers whose
   * names are registered in {@link YaplNamedCommands}.
   */
  public static Command pathfindWithEvents(
      YaplMotionController controller, Pose2d blueGoalPose, List<YaplPathEvent> events) {
    Objects.requireNonNull(controller, "controller must not be null");
    Objects.requireNonNull(blueGoalPose, "blueGoalPose must not be null");
    YaplEventTracker tracker = new YaplEventTracker(events);

    return Command.noRequirements()
        .executing(
            coroutine -> {
              tracker.reset();
              double startDist =
                  Math.max(
                      1e-6,
                      controller
                          .getPose()
                          .getTranslation()
                          .getDistance(blueGoalPose.getTranslation()));
              double elapsedSec = 0.0;
              var driveHandle =
                  coroutine.fork(YaplCommands3.pathfindToPose(controller, blueGoalPose));
              while (!driveHandle.isDone()) {
                Pose2d pose = controller.getPose();
                double remaining =
                    pose.getTranslation().getDistance(blueGoalPose.getTranslation());
                double progress = Math.clamp(1.0 - (remaining / startDist), 0.0, 1.0);
                tracker.update(
                    progress,
                    remaining,
                    elapsedSec,
                    pose,
                    name -> create(name).ifPresent(coroutine::fork));
                elapsedSec += 0.02;
                coroutine.yield();
              }
            })
        .named("YaplPathfindWithEvents");
  }
}
