// Copyright (c) 2026 Nathan Moe / Yet Another Pathing Library
// SPDX-License-Identifier: LGPL-3.0-or-later

package yapl.core.safety;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

import java.util.List;
import org.junit.jupiter.api.Test;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.math.kinematics.ChassisVelocities;
import yapl.core.safety.CbfObstacleFilter.CircularObstacle;

class CbfObstacleFilterTest {
  @Test
  void twoObstaclePinchNeverReViolatesFirstObstacle() {
    CbfObstacleFilter filter = new CbfObstacleFilter(1.0);
    Translation2d robot = new Translation2d(0.0, 0.0);
    List<CircularObstacle> obstacles =
        List.of(
            new CircularObstacle(new Translation2d(1.0, 0.0), 1.0),
            new CircularObstacle(new Translation2d(-1.0, 0.0), 1.0));

    ChassisVelocities safe =
        filter.filter(robot, new ChassisVelocities(2.0, 1.0, 0.0), obstacles, 4.0);

    // Both obstacles are at h = 0 along +X and -X, so safe vx must be ~0 while vy stays free.
    assertTrue(Math.abs(safe.vxMetersPerSecond) <= 1e-3, "vx must satisfy both +X and -X barriers");
    assertEquals(1.0, safe.vyMetersPerSecond, 1e-3);
  }

  @Test
  void infeasibleOverlappingPinchFailsClosedToZeroLinearVelocity() {
    CbfObstacleFilter filter = new CbfObstacleFilter(2.0);
    Translation2d robot = new Translation2d(0.0, 0.0);
    // Robot is strictly inside both clearance radii on opposite sides -> infeasible half-spaces.
    List<CircularObstacle> obstacles =
        List.of(
            new CircularObstacle(new Translation2d(0.5, 0.0), 1.0),
            new CircularObstacle(new Translation2d(-0.5, 0.0), 1.0));

    ChassisVelocities safe =
        filter.filter(robot, new ChassisVelocities(2.0, 0.5, 1.0), obstacles, 4.0);

    assertEquals(0.0, safe.vxMetersPerSecond, 1e-9);
    assertEquals(0.0, safe.vyMetersPerSecond, 1e-9);
    assertEquals(1.0, safe.omegaRadiansPerSecond, 1e-9);
  }
}
