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
import yapl.core.YaplMotionController;
import yapl.core.control.PolarDriveToPose;
import yapl.core.control.PolylineFollower;
import yapl.core.nav.BitSetThetaStarPathfinder;
import yapl.core.nav.NavGrid;
import yapl.core.safety.CbfObstacleFilter;

final class YaplCommands3Test {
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
    YaplMotionController ctrl =
        new YaplMotionController(
            new BitSetThetaStarPathfinder(grid),
            PolylineFollower.defaultSwerve(),
            PolarDriveToPose.defaultSwerve(),
            CbfObstacleFilter.defaultFilter(),
            new AllianceFlipper(10.0, 6.0, FlipMode.ROTATIONAL_180),
            () -> false);
    AtomicReference<Pose2d> pose = new AtomicReference<>(new Pose2d(1.0, 1.0, Rotation2d.ZERO));
    AtomicReference<ChassisVelocities> cmdOut = new AtomicReference<>(new ChassisVelocities());
    DriveInterface drive = new DriveInterface(pose::get, cmdOut::get, cmdOut::set);

    Command cmd =
        YaplCommands3.driveToPose(
            ctrl,
            drive,
            driveMech,
            new Pose2d(3.0, 1.0, Rotation2d.ZERO),
            MotionConstraints.defaultSwerve());

    scheduler.schedule(cmd);
    scheduler.run();
    assertTrue(Math.hypot(cmdOut.get().vx, cmdOut.get().vy) > 0.0);

    scheduler.cancel(cmd);
    scheduler.run();
    assertEquals(0.0, cmdOut.get().vx, 1e-9);
    assertEquals(0.0, cmdOut.get().vy, 1e-9);
    assertEquals(YaplMotionController.MotionState.IDLE, ctrl.getState());
  }
}
