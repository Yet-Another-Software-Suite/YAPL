// Copyright (c) 2026 Nathan Moe / Yet Another Pathing Library
// SPDX-License-Identifier: LGPL-3.0-or-later

package yapl.core;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

import java.util.List;
import java.util.OptionalDouble;
import org.junit.jupiter.api.Test;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.math.kinematics.ChassisVelocities;
import yapl.core.control.PolarDriveToPose;
import yapl.core.safety.CbfObstacleFilter;
import yapl.core.safety.CbfObstacleFilter.CircularObstacle;

final class YaplMathControlAuditTest {

  @Test
  void cbfObstacleFilterFailsClosedOnExactCenterOverlap() {
    CbfObstacleFilter filter = CbfObstacleFilter.defaultFilter();
    CircularObstacle obs = new CircularObstacle(new Translation2d(2.0, 2.0), 0.75);
    ChassisVelocities out =
        filter.filter(
            new Translation2d(2.0, 2.0),
            new ChassisVelocities(2.0, 0.0, 0.5),
            List.of(obs),
            4.0);
    assertEquals(0.0, out.vx, 1e-9);
    assertEquals(0.0, out.vy, 1e-9);
    assertEquals(0.5, out.omega, 1e-9);
  }

  @Test
  void polarDriveToPoseArrivesOnPositionWhenRotationOverrideIsActive() {
    PolarDriveToPose controller = new PolarDriveToPose(3.5, 6.0, 0.04);
    MotionConstraints constraints = MotionConstraints.defaultSwerve();
    Pose2d current = new Pose2d(2.0, 3.0, new Rotation2d());
    // Goal has same translation but 90 deg different heading while rotationOverride is active.
    Pose2d goal = new Pose2d(2.0, 3.0, Rotation2d.fromRadians(Math.PI * 0.5));

    for (int i = 0; i < 3; i++) {
      controller.calculate(current, goal, constraints, 0.02, () -> OptionalDouble.of(1.2));
    }
    assertTrue(controller.isArrived());
  }
}
