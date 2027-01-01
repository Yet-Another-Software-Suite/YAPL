// Copyright (c) 2026 Yet Another Software Suite
// SPDX-License-Identifier: LGPL-3.0-or-later

package yapl.commands3;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

import java.util.concurrent.atomic.AtomicReference;
import org.junit.jupiter.api.BeforeAll;
import org.junit.jupiter.api.Test;
import org.wpilib.command3.Command;
import org.wpilib.command3.Mechanism;
import org.wpilib.command3.Scheduler;
import org.wpilib.hardware.hal.HAL;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.kinematics.ChassisVelocities;
import org.wpilib.simulation.DriverStationSim;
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

final class PathingCommands3Test {
  @BeforeAll
  static void initHal() {
    HAL.initialize();
    DriverStationSim.setDsAttached(true);
    DriverStationSim.setEnabled(true);
    DriverStationSim.notifyNewData();
  }

  @Test
  void driveToPoseCoroutineRunsAndUnwindsCleanlyOnCancel() {
    Scheduler scheduler = Scheduler.createIndependentScheduler();
    Mechanism driveMech =
        new Mechanism() {
          @Override
          public Scheduler getRegisteredScheduler() {
            return scheduler;
          }
        };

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

    Command cmd =
        PathingCommands.driveToPose(
            ctrl,
            drive,
            driveMech,
            new Pose2d(2.0, 2.0, Rotation2d.fromDegrees(180.0)),
            MotionConstraints.defaultSwerve());

    scheduler.schedule(cmd);
    scheduler.run();
    assertTrue(Math.hypot(cmdOut.get().vx, cmdOut.get().vy) > 0.0);

    scheduler.cancel(cmd);
    scheduler.run();
    assertEquals(0.0, cmdOut.get().vx, 1e-9);
    assertEquals(0.0, cmdOut.get().vy, 1e-9);
    assertEquals(MotionController.MotionState.IDLE, ctrl.getState());
  }

  @Test
  void pathfindToFieldPoseDoesNotFlipGoalOnRedAlliance() {
    Scheduler scheduler = Scheduler.createIndependentScheduler();
    Mechanism driveMech =
        new Mechanism() {
          @Override
          public Scheduler getRegisteredScheduler() {
            return scheduler;
          }
        };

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

    Pose2d fieldGoal = new Pose2d(2.0, -1.0, Rotation2d.fromDegrees(45.0));
    Command cmd =
        PathingCommands.pathfindToFieldPose(
            ctrl, drive, driveMech, fieldGoal, MotionConstraints.defaultSwerve());

    scheduler.schedule(cmd);
    scheduler.run();
    assertEquals(2.0, ctrl.getActiveGoal().getX(), 1e-9);
    assertEquals(-1.0, ctrl.getActiveGoal().getY(), 1e-9);
    assertEquals(45.0, ctrl.getActiveGoal().getRotation().getDegrees(), 1e-9);
    assertTrue(Math.hypot(cmdOut.get().vx, cmdOut.get().vy) > 0.0);

    scheduler.cancel(cmd);
    scheduler.run();
    assertEquals(0.0, cmdOut.get().vx, 1e-9);
    assertEquals(0.0, cmdOut.get().vy, 1e-9);
    assertEquals(MotionController.MotionState.IDLE, ctrl.getState());
  }
}
