// Copyright (c) 2026 Yet Another Software Suite
// SPDX-License-Identifier: LGPL-3.0-or-later

package yapl.commands2;

import java.util.Objects;
import org.wpilib.command2.Command;
import org.wpilib.command2.FunctionalCommand;
import org.wpilib.command2.Subsystem;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.system.Timer;
import yapl.core.DriveInterface;
import yapl.core.MotionConstraints;
import yapl.core.MotionController;
import yapl.core.trajectory.TrajectorySource;

/**
 * Thin WPILib Commands v2 wrapper around {@link MotionController}.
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
      Subsystem driveSubsystem,
      Pose2d blueAllianceGoal,
      MotionConstraints constraints) {
    Objects.requireNonNull(controller, "controller must not be null");
    Objects.requireNonNull(drive, "drive must not be null");
    Objects.requireNonNull(driveSubsystem, "driveSubsystem must not be null");

    double[] lastTime = new double[1];
    return new FunctionalCommand(
        () -> {
          lastTime[0] = Timer.getTimestamp();
          controller.startPathfindToPose(
              drive.poseSupplier().get(),
              drive.fieldSpeedsSupplier().get(),
              blueAllianceGoal,
              constraints);
        },
        () -> {
          double now = Timer.getTimestamp();
          double dt = Math.clamp(now - lastTime[0], 1e-3, 0.1);
          lastTime[0] = now;
          drive.fieldSpeedsConsumer().accept(controller.update(drive.poseSupplier().get(), dt));
        },
        interrupted -> {
          if (interrupted) {
            controller.cancel();
          }
          drive.stop();
        },
        controller::isFinished,
        driveSubsystem);
  }

  /**
   * Plans a path to an exact physical field pose without alliance flipping (for example from a
   * Driver Station Tap-to-Go target).
   */
  public static Command pathfindToFieldPose(
      MotionController controller,
      DriveInterface drive,
      Subsystem driveSubsystem,
      Pose2d fieldGoal,
      MotionConstraints constraints) {
    Objects.requireNonNull(controller, "controller must not be null");
    Objects.requireNonNull(drive, "drive must not be null");
    Objects.requireNonNull(driveSubsystem, "driveSubsystem must not be null");
    Objects.requireNonNull(fieldGoal, "fieldGoal must not be null");
    Objects.requireNonNull(constraints, "constraints must not be null");

    double[] lastTime = new double[1];
    return new FunctionalCommand(
        () -> {
          lastTime[0] = Timer.getTimestamp();
          controller.startPathfindToFieldPose(
              drive.poseSupplier().get(),
              drive.fieldSpeedsSupplier().get(),
              fieldGoal,
              constraints);
        },
        () -> {
          double now = Timer.getTimestamp();
          double dt = Math.clamp(now - lastTime[0], 1e-3, 0.1);
          lastTime[0] = now;
          drive.fieldSpeedsConsumer().accept(controller.update(drive.poseSupplier().get(), dt));
        },
        interrupted -> {
          if (interrupted) {
            controller.cancel();
          }
          drive.stop();
        },
        controller::isFinished,
        driveSubsystem);
  }

  public static Command driveToPose(
      MotionController controller,
      DriveInterface drive,
      Subsystem driveSubsystem,
      Pose2d blueAllianceGoal,
      MotionConstraints constraints) {
    Objects.requireNonNull(controller, "controller must not be null");
    Objects.requireNonNull(drive, "drive must not be null");
    Objects.requireNonNull(driveSubsystem, "driveSubsystem must not be null");

    double[] lastTime = new double[1];
    return new FunctionalCommand(
        () -> {
          lastTime[0] = Timer.getTimestamp();
          controller.startDriveToPose(drive.poseSupplier().get(), blueAllianceGoal, constraints);
        },
        () -> {
          double now = Timer.getTimestamp();
          double dt = Math.clamp(now - lastTime[0], 1e-3, 0.1);
          lastTime[0] = now;
          drive.fieldSpeedsConsumer().accept(controller.update(drive.poseSupplier().get(), dt));
        },
        interrupted -> {
          if (interrupted) {
            controller.cancel();
          }
          drive.stop();
        },
        controller::isFinished,
        driveSubsystem);
  }

  public static Command followTrajectory(
      MotionController controller,
      DriveInterface drive,
      Subsystem driveSubsystem,
      TrajectorySource trajectory,
      MotionConstraints constraints) {
    Objects.requireNonNull(controller, "controller must not be null");
    Objects.requireNonNull(drive, "drive must not be null");
    Objects.requireNonNull(driveSubsystem, "driveSubsystem must not be null");
    Objects.requireNonNull(trajectory, "trajectory must not be null");

    double[] lastTime = new double[1];
    return new FunctionalCommand(
        () -> {
          lastTime[0] = Timer.getTimestamp();
          controller.startFollowTrajectory(drive.poseSupplier().get(), trajectory, constraints);
        },
        () -> {
          double now = Timer.getTimestamp();
          double dt = Math.clamp(now - lastTime[0], 1e-3, 0.1);
          lastTime[0] = now;
          drive.fieldSpeedsConsumer().accept(controller.update(drive.poseSupplier().get(), dt));
        },
        interrupted -> {
          if (interrupted) {
            controller.cancel();
          }
          drive.stop();
        },
        controller::isFinished,
        driveSubsystem);
  }
}
