// Copyright (c) 2026 Nathan Moe / Yet Another Pathing Library
// SPDX-License-Identifier: LGPL-3.0-or-later

package yapl.core;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertThrows;
import static org.junit.jupiter.api.Assertions.assertTrue;

import java.util.Optional;
import org.junit.jupiter.api.Test;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.kinematics.ChassisVelocities;
import yapl.core.AllianceFlipper.FlipMode;
import yapl.core.YaplMotionController.MotionState;
import yapl.core.control.PolarDriveToPose;
import yapl.core.control.PolylineFollower;
import yapl.core.nav.BitSetThetaStarPathfinder;
import yapl.core.nav.NavGrid;
import yapl.core.safety.CbfObstacleFilter;
import yapl.core.trajectory.TrajectorySample;
import yapl.core.trajectory.TrajectorySource;

class YaplP1HardeningTest {
  @Test
  void mirrorYFlipsYCoordinateAndHeading() {
    AllianceFlipper flipper = new AllianceFlipper(16.5, 8.2, FlipMode.MIRROR_Y);
    Pose2d flipped = flipper.flip(new Pose2d(3.0, 2.0, Rotation2d.fromDegrees(30.0)));
    assertEquals(3.0, flipped.getX(), 1e-9);
    assertEquals(6.2, flipped.getY(), 1e-9);
    assertEquals(-30.0, flipped.getRotation().getDegrees(), 1e-6);
  }

  @Test
  void navGridRejectsInvertedOrNonFiniteStaticRect() {
    NavGrid grid = new NavGrid(16.5, 8.2, 0.25);
    assertThrows(IllegalArgumentException.class, () -> grid.addStaticRect(5.0, 1.0, 2.0, 3.0, 0.0));
    assertThrows(
        IllegalArgumentException.class, () -> grid.addStaticRect(1.0, 4.0, 2.0, 1.0, 0.0));
    assertThrows(
        IllegalArgumentException.class, () -> grid.addStaticRect(Double.NaN, 1.0, 2.0, 3.0, 0.0));
  }

  @Test
  void controllerFollowsTrajectoryAndReachesArrived() {
    NavGrid grid = new NavGrid(16.5, 8.2, 0.25);
    YaplMotionController controller =
        new YaplMotionController(
            new BitSetThetaStarPathfinder(grid),
            PolylineFollower.defaultSwerve(),
            PolarDriveToPose.defaultSwerve(),
            CbfObstacleFilter.defaultFilter(),
            new AllianceFlipper(16.5, 8.2, FlipMode.ROTATIONAL_180),
            () -> false);

    TrajectorySource line =
        new TrajectorySource() {
          @Override
          public Optional<TrajectorySample> sampleAt(double t, boolean flipForRed) {
            return Optional.of(
                new TrajectorySample(
                    t,
                    new Pose2d(t * 2.0, 0.0, new Rotation2d()),
                    new ChassisVelocities(2.0, 0.0, 0.0)));
          }

          @Override
          public double totalTimeSeconds() {
            return 0.5;
          }
        };

    MotionState start =
        controller.startFollowTrajectory(
            new Pose2d(0.0, 0.0, new Rotation2d()), line, MotionConstraints.defaultSwerve());
    assertEquals(MotionState.FOLLOWING_TRAJECTORY, start);

    ChassisVelocities mid = controller.update(new Pose2d(0.0, 0.0, new Rotation2d()), 0.1);
    assertTrue(mid.vx > 0.0, "Trajectory tracking must command positive vx");

    controller.update(new Pose2d(1.0, 0.0, new Rotation2d()), 0.5);
    assertEquals(MotionState.ARRIVED, controller.getState());
  }
}
