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
import yapl.core.MotionController.MotionState;
import yapl.core.control.PolarDriveToPose;
import yapl.core.control.PolylineFollower;
import yapl.core.nav.BitSetThetaStarPathfinder;
import yapl.core.nav.NavGrid;
import yapl.core.safety.CbfObstacleFilter;
import yapl.core.safety.CbfObstacleFilter.CircularObstacle;

class MotionControllerTest {
  @Test
  void routesAroundObstacleHandsOffToPolarAlignAndArrivesCleanly() {
    NavGrid grid = new NavGrid(16.54, 8.21, 0.20);
    grid.addStaticRect(-0.73, -1.595, 0.77, 1.605, 0.45);
    MotionController ctrl =
        new MotionController(
            new BitSetThetaStarPathfinder(grid),
            PolylineFollower.defaultSwerve(),
            PolarDriveToPose.defaultSwerve(),
            CbfObstacleFilter.defaultFilter(),
            new AllianceFlipper(16.54, 8.21, FlipMode.ROTATIONAL_180),
            () -> false);

    Pose2d pose = new Pose2d(6.27, 0.005, Rotation2d.fromDegrees(180.0));
    Pose2d goal = new Pose2d(-4.73, 0.005, Rotation2d.fromDegrees(-90.0));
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
    MotionController ctrl =
        new MotionController(
            new BitSetThetaStarPathfinder(grid),
            PolylineFollower.defaultSwerve(),
            PolarDriveToPose.defaultSwerve(),
            CbfObstacleFilter.defaultFilter(),
            new AllianceFlipper(16.54, 8.21, FlipMode.ROTATIONAL_180),
            () -> false);

    ctrl.setRotationOverride(() -> OptionalDouble.of(1.5));
    ctrl.setDynamicObstacles(List.of(new CircularObstacle(new Translation2d(5.77, 2.105), 0.7)));

    Pose2d stuckPose = new Pose2d(6.27, 2.105, Rotation2d.fromDegrees(180.0));
    Pose2d goal = new Pose2d(3.27, 2.105, Rotation2d.fromDegrees(180.0));
    MotionConstraints shortStall = new MotionConstraints(4.0, 6.0, 6.0, 12.0, 0.05, 0.05, 0.8, 0.4);
    ctrl.startPathfindToPose(stuckPose, new ChassisVelocities(), goal, shortStall);

    ChassisVelocities cmd = ctrl.update(stuckPose, 0.02);
    // The obstacle is on the -X side of the robot.
    assertTrue(cmd.vx >= -1e-6);
    assertTrue(cmd.omega > 0.0);

    for (int i = 0; i < 25; i++) {
      ctrl.update(stuckPose, 0.02);
    }
    assertEquals(MotionState.STALLED, ctrl.getState());
  }

  @Test
  void fuzzUpdatesAlwaysProduceFiniteBoundedVelocities() {
    NavGrid grid = new NavGrid(16.54, 8.21, 0.25);
    MotionController ctrl =
        new MotionController(
            new BitSetThetaStarPathfinder(grid),
            PolylineFollower.defaultSwerve(),
            PolarDriveToPose.defaultSwerve(),
            CbfObstacleFilter.defaultFilter(),
            new AllianceFlipper(16.54, 8.21, FlipMode.ROTATIONAL_180),
            () -> false);
    MotionConstraints c = MotionConstraints.defaultSwerve();
    SplittableRandom rng = new SplittableRandom(20270302L);
    ctrl.startDriveToPose(
        new Pose2d(7.27, 3.105, Rotation2d.fromDegrees(180.0)),
        new Pose2d(3.27, -0.895, Rotation2d.fromDegrees(180.0)),
        c);

    for (int i = 0; i < 500; i++) {
      Pose2d p =
          new Pose2d(
              rng.nextDouble(-7.73, 7.77),
              rng.nextDouble(-3.395, 3.605),
              Rotation2d.fromRadians(rng.nextDouble(-Math.PI, Math.PI)));
      ChassisVelocities v = ctrl.update(p, 0.02);
      assertTrue(Double.isFinite(v.vx));
      assertTrue(Double.isFinite(v.vy));
      assertTrue(Double.isFinite(v.omega));
      assertTrue(Math.hypot(v.vx, v.vy) <= c.maxLinearMps() + 1e-6);
    }
  }

  @Test
  void redGoalIsReachedAtTheSamePhysicalPlaceInBothCoordinateSystems() {
    double length = 16.0;
    double width = 8.0;
    Pose2d blueWallStart = new Pose2d(3.1, 2.1, Rotation2d.fromDegrees(20.0));
    Pose2d blueWallGoal = new Pose2d(6.1, 3.1, Rotation2d.fromDegrees(90.0));

    Pose2d blueWallEnd =
        driveOnRed(length, width, FieldCoordinateSystem.BLUE_WALL, blueWallStart, blueWallGoal);
    Pose2d centeredEnd =
        driveOnRed(
            length,
            width,
            FieldCoordinateSystem.CENTER_RED,
            FieldCoordinateSystem.blueWallToCenterRed(blueWallStart, length, width),
            FieldCoordinateSystem.blueWallToCenterRed(blueWallGoal, length, width));

    double tolerance = MotionConstraints.defaultSwerve().positionToleranceMeters();
    assertEquals(9.9, blueWallEnd.getX(), tolerance);
    assertEquals(4.9, blueWallEnd.getY(), tolerance);
    Pose2d physical = FieldCoordinateSystem.centerRedToBlueWall(centeredEnd, length, width);
    assertEquals(blueWallEnd.getX(), physical.getX(), 1e-6);
    assertEquals(blueWallEnd.getY(), physical.getY(), 1e-6);
    assertEquals(0.0, blueWallEnd.getRotation().minus(physical.getRotation()).getRadians(), 1e-6);
  }

  private static Pose2d driveOnRed(
      double length, double width, FieldCoordinateSystem system, Pose2d start, Pose2d goal) {
    MotionController ctrl =
        new MotionController(
            new BitSetThetaStarPathfinder(new NavGrid(length, width, 0.25, system)),
            PolylineFollower.defaultSwerve(),
            PolarDriveToPose.defaultSwerve(),
            CbfObstacleFilter.defaultFilter(),
            new AllianceFlipper(length, width, FlipMode.ROTATIONAL_180, system),
            () -> true);
    ctrl.startPathfindToPose(
        start, new ChassisVelocities(), goal, MotionConstraints.defaultSwerve());
    Pose2d pose = start;
    for (int i = 0; i < 600 && !ctrl.isFinished(); i++) {
      ChassisVelocities v = ctrl.update(pose, 0.02);
      pose =
          new Pose2d(
              pose.getX() + v.vx * 0.02,
              pose.getY() + v.vy * 0.02,
              pose.getRotation().plus(Rotation2d.fromRadians(v.omega * 0.02)));
    }
    assertEquals(MotionState.ARRIVED, ctrl.getState());
    return pose;
  }
}
