// Copyright (c) 2026 Nathan Moe / Yet Another Pathing Library
// SPDX-License-Identifier: LGPL-3.0-or-later

package yapl.core.control;

import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;

import java.util.OptionalDouble;
import org.junit.jupiter.api.Test;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.kinematics.ChassisVelocities;
import yapl.core.MotionConstraints;

class PolarDriveToPoseTest {
  @Test
  void enforcesLinearAndAngularAccelerationLimitsPerStep() {
    PolarDriveToPose aligner = PolarDriveToPose.defaultSwerve();
    MotionConstraints limits =
        new MotionConstraints(4.0, 2.0, 6.0, 4.0, 0.04, Math.toRadians(2.5), 1.0, 5.0);
    double dt = 0.02;

    ChassisVelocities first =
        aligner.calculate(
            new Pose2d(0.0, 0.0, Rotation2d.kZero),
            new Pose2d(3.0, 0.0, Rotation2d.fromDegrees(90.0)),
            limits,
            dt,
            OptionalDouble::empty);

    double linearSpeed = Math.hypot(first.vxMetersPerSecond, first.vyMetersPerSecond);
    assertTrue(
        linearSpeed <= limits.maxLinearAccelMps2() * dt + 1e-9,
        "Linear speed step must respect maxLinearAccelMps2 * dt");
    assertTrue(
        Math.abs(first.omegaRadiansPerSecond) <= limits.maxAngularAccelRadPerSec2() * dt + 1e-9,
        "Angular speed step must respect maxAngularAccelRadPerSec2 * dt");
  }

  @Test
  void reachesArrivalOnlyAfterConvergenceHoldDuration() {
    PolarDriveToPose aligner = new PolarDriveToPose(3.5, 6.0, 0.06);
    MotionConstraints limits = MotionConstraints.defaultSwerve();
    Pose2d goal = new Pose2d(1.0, 1.0, Rotation2d.kZero);

    aligner.calculate(goal, goal, limits, 0.02, OptionalDouble::empty);
    assertFalse(aligner.isArrived());
    aligner.calculate(goal, goal, limits, 0.02, OptionalDouble::empty);
    assertFalse(aligner.isArrived());
    aligner.calculate(goal, goal, limits, 0.02, OptionalDouble::empty);
    assertTrue(aligner.isArrived());
  }
}
