// Copyright (c) 2026 Yet Another Software Suite
// SPDX-License-Identifier: LGPL-3.0-or-later

package yapl.commands2;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

import java.util.concurrent.atomic.AtomicReference;
import org.junit.jupiter.api.Test;
import org.wpilib.command2.Command;
import org.wpilib.command2.Subsystem;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.kinematics.ChassisVelocities;
import yapl.core.AllianceFlipper;
import yapl.core.AllianceFlipper.FlipMode;
import yapl.core.DriveInterface;
import yapl.core.MotionConstraints;
import yapl.core.MotionController;
import yapl.core.control.PolarDriveToPose;
import yapl.core.control.PolylineFollower;
import yapl.core.nav.BitSetThetaStarPathfinder;
import yapl.core.nav.NavGrid;
import yapl.core.safety.CbfObstacleFilter;

final class PathingCommands2Test {

  @Test
  void driveToPoseCommandExecutesAndStopsCleanlyOnCancel() {
    NavGrid grid = new NavGrid(10.0, 6.0, 0.25);
    MotionController ctrl =
        new MotionController(
            new BitSetThetaStarPathfinder(grid),
            PolylineFollower.defaultSwerve(),
            PolarDriveToPose.defaultSwerve(),
            CbfObstacleFilter.defaultFilter(),
            new AllianceFlipper(10.0, 6.0, FlipMode.ROTATIONAL_180),
            () -> false);
    AtomicReference<Pose2d> pose =
        new AtomicReference<>(new Pose2d(4.0, 2.0, Rotation2d.fromDegrees(180.0)));
    AtomicReference<ChassisVelocities> cmdOut = new AtomicReference<>(new ChassisVelocities());
    DriveInterface drive = new DriveInterface(pose::get, cmdOut::get, cmdOut::set);
    Subsystem dummyDrive = new Subsystem() {};

    Command cmd =
        PathingCommands.driveToPose(
            ctrl,
            drive,
            dummyDrive,
            new Pose2d(2.0, 2.0, Rotation2d.fromDegrees(180.0)),
            MotionConstraints.defaultSwerve());

    cmd.initialize();
    cmd.execute();
    assertTrue(Math.hypot(cmdOut.get().vx, cmdOut.get().vy) > 0.0);

    cmd.end(true);
    assertEquals(0.0, cmdOut.get().vx, 1e-9);
    assertEquals(0.0, cmdOut.get().vy, 1e-9);
    assertEquals(MotionController.MotionState.IDLE, ctrl.getState());
  }

  @Test
  void pathfindToFieldPoseDoesNotFlipGoalOnRedAlliance() {
    NavGrid grid = new NavGrid(10.0, 6.0, 0.25);
    MotionController ctrl =
        new MotionController(
            new BitSetThetaStarPathfinder(grid),
            PolylineFollower.defaultSwerve(),
            PolarDriveToPose.defaultSwerve(),
            CbfObstacleFilter.defaultFilter(),
            new AllianceFlipper(10.0, 6.0, FlipMode.ROTATIONAL_180),
            () -> true);
    AtomicReference<Pose2d> pose = new AtomicReference<>(new Pose2d(-3.0, 0.0, new Rotation2d()));
    AtomicReference<ChassisVelocities> cmdOut = new AtomicReference<>(new ChassisVelocities());
    DriveInterface drive = new DriveInterface(pose::get, cmdOut::get, cmdOut::set);
    Subsystem dummyDrive = new Subsystem() {};

    Pose2d fieldGoal = new Pose2d(2.0, -1.0, Rotation2d.fromDegrees(45.0));
    Command cmd =
        PathingCommands.pathfindToFieldPose(
            ctrl, drive, dummyDrive, fieldGoal, MotionConstraints.defaultSwerve());

    cmd.initialize();
    assertEquals(2.0, ctrl.getActiveGoal().getX(), 1e-9);
    assertEquals(-1.0, ctrl.getActiveGoal().getY(), 1e-9);
    assertEquals(45.0, ctrl.getActiveGoal().getRotation().getDegrees(), 1e-9);
    cmd.execute();
    assertTrue(Math.hypot(cmdOut.get().vx, cmdOut.get().vy) > 0.0);

    cmd.end(true);
    assertEquals(MotionController.MotionState.IDLE, ctrl.getState());
  }
}
