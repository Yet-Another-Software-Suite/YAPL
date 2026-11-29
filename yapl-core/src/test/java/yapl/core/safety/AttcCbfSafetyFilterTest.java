// Copyright (c) 2026 Nathan Moe / Yet Another Pathing Library
// SPDX-License-Identifier: LGPL-3.0-or-later

package yapl.core.safety;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

import java.util.List;
import org.junit.jupiter.api.Test;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.math.kinematics.ChassisVelocities;

class AttcCbfSafetyFilterTest {

  @Test
  void deflectsVelocityAwayFromApproachingAdversarialReachabilityTube() {
    AttcCbfSafetyFilter filter = new AttcCbfSafetyFilter(1.2, 0.25, 4.5);
    AttcCbfSafetyFilter.AdversarialObstacle defender =
        new AttcCbfSafetyFilter.AdversarialObstacle(
            new Translation2d(2.0, 0.0), -2.0, 0.0, 0.85, 4.0, 0.10);

    double rEff = filter.effectiveTubeRadiusMeters(defender);
    assertEquals(0.85 + 0.10 + 0.5 * 4.0 * 0.0625, rEff, 1e-9);

    ChassisVelocities safe =
        filter.filter(
            new Translation2d(0.0, 0.0), new ChassisVelocities(3.5, 0.5, 0.0), List.of(defender));
    assertTrue(safe.vx < 3.5, "Closing vx must be reduced by aTTC-CBF");
  }

  @Test
  void failsClosedOnNaNInputsAndTightTwoObstaclePinch() {
    AttcCbfSafetyFilter filter = new AttcCbfSafetyFilter(1.0, 0.20, 4.5);
    ChassisVelocities nanOut =
        filter.filter(
            new Translation2d(Double.NaN, 0.0), new ChassisVelocities(2.0, 0.0, 0.0), List.of());
    assertEquals(0.0, nanOut.vx, 1e-12);
    assertEquals(0.0, nanOut.vy, 1e-12);

    AttcCbfSafetyFilter.AdversarialObstacle left =
        new AttcCbfSafetyFilter.AdversarialObstacle(
            new Translation2d(-0.5, 0.0), 1.0, 0.0, 0.9, 2.0, 0.1);
    AttcCbfSafetyFilter.AdversarialObstacle right =
        new AttcCbfSafetyFilter.AdversarialObstacle(
            new Translation2d(0.5, 0.0), -1.0, 0.0, 0.9, 2.0, 0.1);
    ChassisVelocities pinched =
        filter.filter(
            new Translation2d(0.0, 0.0),
            new ChassisVelocities(1.0, 0.0, 0.0),
            List.of(left, right));
    assertEquals(0.0, pinched.vx, 1e-12);
    assertEquals(0.0, pinched.vy, 1e-12);
  }
}
