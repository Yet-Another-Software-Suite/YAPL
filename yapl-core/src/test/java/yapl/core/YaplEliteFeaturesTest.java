// Copyright (c) 2026 Nathan Moe / Yet Another Pathing Library
// SPDX-License-Identifier: LGPL-3.0-or-later

package yapl.core;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

import java.util.List;
import org.junit.jupiter.api.Test;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.math.kinematics.ChassisVelocities;
import yapl.core.control.AutoHandoffGenerator;
import yapl.core.control.AutoHandoffGenerator.WaypointProfile;
import yapl.core.control.CoupledSwerveAccelLimiter;
import yapl.core.nav.BoundedPathCache;

final class YaplEliteFeaturesTest {

  @Test
  void coupledAccelLimiterTapersWithSpeedAndZeroesOnXLock() {
    CoupledSwerveAccelLimiter limiter =
        new CoupledSwerveAccelLimiter(CoupledSwerveAccelLimiter.Config.defaultSwerve());
    assertTrue(limiter.maxMotorForwardAccelMps2(4.0) < limiter.maxMotorForwardAccelMps2(0.5));

    limiter.reset(0.0, 0.0);
    ChassisVelocities step = limiter.limit(new ChassisVelocities(4.8, 0.0, 0.0), 0.02);
    assertTrue(step.vx > 0.0 && step.vx <= limiter.maxTiltAccelMps2() * 0.02 + 1e-6);

    limiter.setXLockDefenseActive(true);
    ChassisVelocities locked = limiter.limit(new ChassisVelocities(3.0, 2.0, 1.5), 0.02);
    assertEquals(0.0, locked.vx, 1e-9);
    assertEquals(0.0, locked.vy, 1e-9);
    assertEquals(0.0, locked.omega, 1e-9);
  }

  @Test
  void boundedPathCacheEnforcesCapacityAndEpochInvalidation() {
    BoundedPathCache cache = new BoundedPathCache(2, 0.5);
    List<Translation2d> p1 = List.of(new Translation2d(0.0, 0.0), new Translation2d(4.0, 0.0));
    cache.put(new Translation2d(0.0, 0.0), new Translation2d(4.0, 0.0), p1, 1L);
    assertTrue(
        cache.lookup(new Translation2d(0.2, 0.1), new Translation2d(3.9, 0.0), 1L).isPresent());

    // Epoch change invalidates stale entries.
    assertTrue(
        cache.lookup(new Translation2d(0.0, 0.0), new Translation2d(4.0, 0.0), 2L).isEmpty());
    assertEquals(0, cache.size());
  }

  @Test
  void autoHandoffGeneratorSlowsSharpCornerAndEnforcesMinRadius() {
    List<Translation2d> pts =
        List.of(
            new Translation2d(0.0, 0.0),
            new Translation2d(2.0, 0.0),
            new Translation2d(2.0, 2.0));
    List<WaypointProfile> profiles = AutoHandoffGenerator.generate(pts, 4.5, 6.0, 0.9);
    assertEquals(3, profiles.size());
    WaypointProfile corner = profiles.get(1);
    assertTrue(corner.handoffRadiusMeters() >= AutoHandoffGenerator.MIN_AUTO_RADIUS_METERS);
    assertTrue(corner.maxCornerSpeedMps() < 4.5 * 0.9);
  }
}
