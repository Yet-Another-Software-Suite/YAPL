// Copyright (c) 2026 Nathan Moe / Yet Another Pathing Library
// SPDX-License-Identifier: LGPL-3.0-or-later

package yapl.commands3;

import java.util.Objects;
import org.wpilib.command3.Command;
import org.wpilib.command3.Mechanism;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.system.Timer;
import yapl.core.DriveInterface;
import yapl.core.MotionConstraints;
import yapl.core.YaplMotionController;
import yapl.core.trajectory.TrajectorySource;

/** Thin WPILib Commands v3 wrapper around {@link YaplMotionController}. */
public final class YaplCommands3 {
  private YaplCommands3() {}

  public static Command pathfindToPose(
      YaplMotionController controller,
      DriveInterface drive,
      Mechanism driveMechanism,
      Pose2d blueOriginGoal,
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
                  blueOriginGoal,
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

  public static Command driveToPose(
      YaplMotionController controller,
      DriveInterface drive,
      Mechanism driveMechanism,
      Pose2d blueOriginGoal,
      MotionConstraints constraints) {
    Objects.requireNonNull(controller, "controller must not be null");
    Objects.requireNonNull(drive, "drive must not be null");
    Objects.requireNonNull(driveMechanism, "driveMechanism must not be null");

    return driveMechanism
        .run(
            coroutine -> {
              double lastTime = Timer.getTimestamp();
              controller.startDriveToPose(drive.poseSupplier().get(), blueOriginGoal, constraints);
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
      YaplMotionController controller,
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
}
