// Copyright (c) 2026 Yet Another Software Suite
// SPDX-License-Identifier: LGPL-3.0-or-later

package yapl.core;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

import java.util.List;
import java.util.OptionalDouble;
import java.util.SplittableRandom;
import org.junit.jupiter.api.Test;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.math.kinematics.ChassisVelocities;
import yapl.core.AllianceFlipper.FlipMode;
import yapl.core.YaplMotionController.MotionState;
import yapl.core.control.PolarDriveToPose;
import yapl.core.control.PolylineFollower;
import yapl.core.nav.BitSetThetaStarPathfinder;
import yapl.core.nav.NavGrid;
import yapl.core.safety.CbfObstacleFilter;
import yapl.core.safety.CbfObstacleFilter.CircularObstacle;

class YaplMotionControllerTest {
  @Test
  void routesAroundObstacleHandsOffToPolarAlignAndArrivesCleanly() {
    NavGrid grid = new NavGrid(16.54, 8.21, 0.20);
    grid.addStaticRect(7.5, 2.5, 9.0, 5.7, 0.45);
    YaplMotionController ctrl =
        new YaplMotionController(
            new BitSetThetaStarPathfinder(grid),
            PolylineFollower.defaultSwerve(),
            PolarDriveToPose.defaultSwerve(),
            CbfObstacleFilter.defaultFilter(),
            new AllianceFlipper(16.54, 8.21, FlipMode.ROTATIONAL_180),
            () -> false);

    Pose2d pose = new Pose2d(2.0, 4.1, Rotation2d.ZERO);
    Pose2d goal = new Pose2d(13.0, 4.1, Rotation2d.fromDegrees(90.0));
    MotionConstraints constraints = MotionConstraints.defaultSwerve();

    assertEquals(
        MotionState.FOLLOWING_POLYLINE,
        ctrl.startPathfindToPose(pose, new ChassisVelocities(), goal, constraints));

    for (int i = 0; i < 600 && !ctrl.isFinished(); i++) {
      ChassisVelocities v = ctrl.update(pose, 0.02);
      pose =
          new Pose2d(
              pose.getX() + v.vx * 0.02,
              pose.getY() + v.vy * 0.02,
              pose.getRotation().plus(Rotation2d.fromRadians(v.omega * 0.02)));
    }

    assertEquals(MotionState.ARRIVED, ctrl.getState());
    assertTrue(
        pose.getTranslation().getDistance(goal.getTranslation())
            <= constraints.positionToleranceMeters());
  }

  @Test
  void rotationOverrideCbfFilterAndStallTimeoutWorkDeterministically() {
    NavGrid grid = new NavGrid(16.54, 8.21, 0.25);
    YaplMotionController ctrl =
        new YaplMotionController(
            new BitSetThetaStarPathfinder(grid),
            PolylineFollower.defaultSwerve(),
            PolarDriveToPose.defaultSwerve(),
            CbfObstacleFilter.defaultFilter(),
            new AllianceFlipper(16.54, 8.21, FlipMode.ROTATIONAL_180),
            () -> false);

    ctrl.setRotationOverride(() -> OptionalDouble.of(1.5));
    ctrl.setDynamicObstacles(List.of(new CircularObstacle(new Translation2d(2.5, 2.0), 0.7)));

    Pose2d stuckPose = new Pose2d(2.0, 2.0, Rotation2d.ZERO);
    Pose2d goal = new Pose2d(5.0, 2.0, Rotation2d.ZERO);
    MotionConstraints shortStall = new MotionConstraints(4.0, 6.0, 6.0, 12.0, 0.05, 0.05, 0.8, 0.4);
    ctrl.startPathfindToPose(stuckPose, new ChassisVelocities(), goal, shortStall);

    ChassisVelocities cmd = ctrl.update(stuckPose, 0.02);
    assertTrue(cmd.vx <= 1e-6);
    assertTrue(cmd.omega > 0.0);

    for (int i = 0; i < 25; i++) {
      ctrl.update(stuckPose, 0.02);
    }
    assertEquals(MotionState.STALLED, ctrl.getState());
  }

  @Test
  void fuzzUpdatesAlwaysProduceFiniteBoundedVelocities() {
    NavGrid grid = new NavGrid(16.54, 8.21, 0.25);
    YaplMotionController ctrl =
        new YaplMotionController(
            new BitSetThetaStarPathfinder(grid),
            PolylineFollower.defaultSwerve(),
            PolarDriveToPose.defaultSwerve(),
            CbfObstacleFilter.defaultFilter(),
            new AllianceFlipper(16.54, 8.21, FlipMode.ROTATIONAL_180),
            () -> false);
    MotionConstraints c = MotionConstraints.defaultSwerve();
    SplittableRandom rng = new SplittableRandom(20270302L);
    ctrl.startDriveToPose(
        new Pose2d(1.0, 1.0, Rotation2d.ZERO), new Pose2d(5.0, 5.0, Rotation2d.ZERO), c);

    for (int i = 0; i < 500; i++) {
      Pose2d p =
          new Pose2d(
              rng.nextDouble(0.5, 16.0),
              rng.nextDouble(0.5, 7.5),
              Rotation2d.fromRadians(rng.nextDouble(-Math.PI, Math.PI)));
      ChassisVelocities v = ctrl.update(p, 0.02);
      assertTrue(Double.isFinite(v.vx));
      assertTrue(Double.isFinite(v.vy));
      assertTrue(Double.isFinite(v.omega));
      assertTrue(Math.hypot(v.vx, v.vy) <= c.maxLinearMps() + 1e-6);
    }
  }
}
