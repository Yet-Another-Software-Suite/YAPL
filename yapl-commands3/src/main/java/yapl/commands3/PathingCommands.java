// Copyright (c) 2026 Yet Another Software Suite
// SPDX-License-Identifier: LGPL-3.0-or-later

package yapl.commands3;

import java.util.Objects;
import org.wpilib.command3.Command;
import org.wpilib.command3.Mechanism;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.system.Timer;
import yapl.core.DriveInterface;
import yapl.core.MotionConstraints;
import yapl.core.MotionController;
import yapl.core.events.EventTracker;
import yapl.core.trajectory.AutoPath;
import yapl.core.trajectory.AutoPlanConfig;
import yapl.core.trajectory.TrajectorySource;

/**
 * Thin WPILib Commands v3 wrapper around {@link MotionController}.
 *
 * <p>Goals and paths are written for the Blue alliance, in the same {@link
 * yapl.core.FieldCoordinateSystem} as the controller's grid and flipper. The default is {@code
 * CENTER_RED}.
 */
public final class PathingCommands {
  private PathingCommands() {}

  public static Command pathfindToPose(
      MotionController controller,
      DriveInterface drive,
      Mechanism driveMechanism,
      Pose2d blueAllianceGoal,
      MotionConstraints constraints) {
    Objects.requireNonNull(controller, "controller must not be null");
    Objects.requireNonNull(drive, "drive must not be null");
    Objects.requireNonNull(driveMechanism, "driveMechanism must not be null");

    return driveMechanism
        .run(
            coroutine -> {
              double lastTime = Timer.getTimestamp();
              controller.startPathfindToPose(
                  drive.poseSupplier().get(),
                  drive.fieldSpeedsSupplier().get(),
                  blueAllianceGoal,
                  constraints);
              while (!controller.isFinished()) {
                double now = Timer.getTimestamp();
                double dt = Math.clamp(now - lastTime, 1e-3, 0.1);
                lastTime = now;
                drive
                    .fieldSpeedsConsumer()
                    .accept(controller.update(drive.poseSupplier().get(), dt));
                coroutine.yield();
              }
              drive.stop();
            })
        .whenCanceled(
            () -> {
              controller.cancel();
              drive.stop();
            })
        .named("YAPL Pathfind To Pose");
  }

  /**
   * Plans a path to an exact physical field pose without alliance flipping (for example from a
   * Driver Station Tap-to-Go target).
   */
  public static Command pathfindToFieldPose(
      MotionController controller,
      DriveInterface drive,
      Mechanism driveMechanism,
      Pose2d fieldGoal,
      MotionConstraints constraints) {
    Objects.requireNonNull(controller, "controller must not be null");
    Objects.requireNonNull(drive, "drive must not be null");
    Objects.requireNonNull(driveMechanism, "driveMechanism must not be null");
    Objects.requireNonNull(fieldGoal, "fieldGoal must not be null");
    Objects.requireNonNull(constraints, "constraints must not be null");

    return driveMechanism
        .run(
            coroutine -> {
              double lastTime = Timer.getTimestamp();
              controller.startPathfindToFieldPose(
                  drive.poseSupplier().get(),
                  drive.fieldSpeedsSupplier().get(),
                  fieldGoal,
                  constraints);
              while (!controller.isFinished()) {
                double now = Timer.getTimestamp();
                double dt = Math.clamp(now - lastTime, 1e-3, 0.1);
                lastTime = now;
                drive
                    .fieldSpeedsConsumer()
                    .accept(controller.update(drive.poseSupplier().get(), dt));
                coroutine.yield();
              }
              drive.stop();
            })
        .whenCanceled(
            () -> {
              controller.cancel();
              drive.stop();
            })
        .named("YAPL Pathfind To Field Pose");
  }

  public static Command driveToPose(
      MotionController controller,
      DriveInterface drive,
      Mechanism driveMechanism,
      Pose2d blueAllianceGoal,
      MotionConstraints constraints) {
    Objects.requireNonNull(controller, "controller must not be null");
    Objects.requireNonNull(drive, "drive must not be null");
    Objects.requireNonNull(driveMechanism, "driveMechanism must not be null");

    return driveMechanism
        .run(
            coroutine -> {
              double lastTime = Timer.getTimestamp();
              controller.startDriveToPose(
                  drive.poseSupplier().get(), blueAllianceGoal, constraints);
              while (!controller.isFinished()) {
                double now = Timer.getTimestamp();
                double dt = Math.clamp(now - lastTime, 1e-3, 0.1);
                lastTime = now;
                drive
                    .fieldSpeedsConsumer()
                    .accept(controller.update(drive.poseSupplier().get(), dt));
                coroutine.yield();
              }
              drive.stop();
            })
        .whenCanceled(
            () -> {
              controller.cancel();
              drive.stop();
            })
        .named("YAPL Drive To Pose");
  }

  public static Command followTrajectory(
      MotionController controller,
      DriveInterface drive,
      Mechanism driveMechanism,
      TrajectorySource trajectory,
      MotionConstraints constraints) {
    Objects.requireNonNull(controller, "controller must not be null");
    Objects.requireNonNull(drive, "drive must not be null");
    Objects.requireNonNull(driveMechanism, "driveMechanism must not be null");
    Objects.requireNonNull(trajectory, "trajectory must not be null");

    return driveMechanism
        .run(
            coroutine -> {
              double lastTime = Timer.getTimestamp();
              controller.startFollowTrajectory(drive.poseSupplier().get(), trajectory, constraints);
              while (!controller.isFinished()) {
                double now = Timer.getTimestamp();
                double dt = Math.clamp(now - lastTime, 1e-3, 0.1);
                lastTime = now;
                drive
                    .fieldSpeedsConsumer()
                    .accept(controller.update(drive.poseSupplier().get(), dt));
                coroutine.yield();
              }
              drive.stop();
            })
        .whenCanceled(
            () -> {
              controller.cancel();
              drive.stop();
            })
        .named("YAPL Follow Trajectory");
  }

  /** Follows a standalone {@link AutoPath} using default {@link AutoPlanConfig} settings. */
  public static Command followAutoPath(
      MotionController controller, DriveInterface drive, Mechanism driveMechanism, AutoPath path) {
    return followAutoPath(controller, drive, driveMechanism, path, AutoPlanConfig.defaults());
  }

  /**
   * Follows a standalone {@link AutoPath} with {@link AutoPlanConfig} constraints, {@link
   * EventTracker} marker dispatch, and configurable end-of-path stopping.
   */
  public static Command followAutoPath(
      MotionController controller,
      DriveInterface drive,
      Mechanism driveMechanism,
      AutoPath path,
      AutoPlanConfig config) {
    Objects.requireNonNull(controller, "controller must not be null");
    Objects.requireNonNull(drive, "drive must not be null");
    Objects.requireNonNull(driveMechanism, "driveMechanism must not be null");
    Objects.requireNonNull(path, "path must not be null");
    Objects.requireNonNull(config, "config must not be null");

    String resolvedName =
        config.commandName().isBlank() ? "YAPL Follow " + path.name() : config.commandName();
    return driveMechanism
        .run(
            coroutine -> {
              EventTracker tracker = new EventTracker(path.events());
              double startTime = Timer.getTimestamp();
              double lastTime = startTime;
              double totalTime = Math.max(1e-6, path.totalTimeSeconds());
              Pose2d endPose = path.waypoints().get(path.waypoints().size() - 1);
              controller.startFollowTrajectory(
                  drive.poseSupplier().get(), path, config.constraints());
              while (!controller.isFinished()) {
                double now = Timer.getTimestamp();
                double dt = Math.clamp(now - lastTime, 1e-3, 0.1);
                lastTime = now;
                Pose2d currentPose = drive.poseSupplier().get();
                double elapsed = Math.max(0.0, now - startTime);
                double progress = Math.clamp(elapsed / totalTime, 0.0, 1.0);
                double remaining =
                    currentPose.getTranslation().getDistance(endPose.getTranslation());
                tracker.update(progress, remaining, elapsed, currentPose, config.onEvent());
                drive.fieldSpeedsConsumer().accept(controller.update(currentPose, dt));
                coroutine.yield();
              }
              if (config.stopAtEnd()) {
                drive.stop();
              }
            })
        .whenCanceled(
            () -> {
              controller.cancel();
              drive.stop();
            })
        .named(resolvedName);
  }
}
