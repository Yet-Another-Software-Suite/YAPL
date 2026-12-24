// Copyright (c) 2026 Yet Another Software Suite
// SPDX-License-Identifier: LGPL-3.0-or-later

package yapl.core;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;

import java.util.List;
import java.util.SplittableRandom;
import org.junit.jupiter.api.Test;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.math.kinematics.ChassisVelocities;
import yapl.core.AllianceFlipper.FlipMode;
import yapl.core.control.AutoHandoffGenerator;
import yapl.core.control.AutoHandoffGenerator.WaypointProfile;
import yapl.core.control.CoupledSwerveAccelLimiter;
import yapl.core.nav.BitSetThetaStarPathfinder;
import yapl.core.nav.NavGrid;

final class PathingSafetyInvariantsTest {

  @Test
  void allianceFlipperIsInvolutionAndPreservesDistancesAcrossAllModes() {
    SplittableRandom rng = new SplittableRandom(20270006L);
    for (FlipMode mode : FlipMode.values()) {
      AllianceFlipper flipper = new AllianceFlipper(16.54, 8.21, mode);
      for (int i = 0; i < 1000; i++) {
        Pose2d a =
            new Pose2d(
                rng.nextDouble(-8.27, 8.27),
                rng.nextDouble(-4.105, 4.105),
                Rotation2d.fromRadians(rng.nextDouble(-Math.PI, Math.PI)));
        Pose2d b =
            new Pose2d(
                rng.nextDouble(-8.27, 8.27),
                rng.nextDouble(-4.105, 4.105),
                Rotation2d.fromRadians(rng.nextDouble(-Math.PI, Math.PI)));

        Pose2d twiceA = flipper.flip(flipper.flip(a));
        assertEquals(a.getX(), twiceA.getX(), 1e-9);
        assertEquals(a.getY(), twiceA.getY(), 1e-9);
        assertEquals(0.0, a.getRotation().minus(twiceA.getRotation()).getRadians(), 1e-9);

        double distBefore = a.getTranslation().getDistance(b.getTranslation());
        double distAfter =
            flipper.flip(a.getTranslation()).getDistance(flipper.flip(b.getTranslation()));
        assertEquals(distBefore, distAfter, 1e-9);
      }
    }
  }

  @Test
  void thetaStarPathMaintainsSweptClearanceAroundStaticAndDynamicObstacles() {
    NavGrid grid = new NavGrid(16.54, 8.21, 0.20);
    grid.addStaticRect(2.77, -1.395, 3.77, 1.605, 0.45);
    grid.addDynamicCircle(new Translation2d(0.77, 0.105), 0.60);

    BitSetThetaStarPathfinder pathfinder = new BitSetThetaStarPathfinder(grid);
    Translation2d start = new Translation2d(6.77, 0.105);
    Translation2d goal = new Translation2d(-2.23, 0.105);
    List<Translation2d> path = pathfinder.findPath(start, goal).orElseThrow();
    assertFalse(path.isEmpty());

    // Sample every 0.02 m along each segment and verify path stays outside obstacle interiors.
    for (int i = 0; i < path.size() - 1; i++) {
      Translation2d p0 = path.get(i);
      Translation2d p1 = path.get(i + 1);
      double len = p0.getDistance(p1);
      int steps = Math.max(1, (int) Math.ceil(len / 0.02));
      for (int s = 0; s <= steps; s++) {
        double t = (double) s / steps;
        double x = p0.getX() + t * (p1.getX() - p0.getX());
        double y = p0.getY() + t * (p1.getY() - p0.getY());
        boolean insideStaticCore = x > 2.77 && x < 3.77 && y > -1.395 && y < 1.605;
        assertFalse(insideStaticCore, "Path entered static obstacle core");
        double distDyn = Math.hypot(x - 0.77, y - 0.105);
        assertTrue(distDyn >= 0.40, "Path clipped dynamic obstacle core");
      }
    }
  }

  @Test
  void accelLimiterAndAutoHandoffStayFiniteAndBoundedUnderFuzzing() {
    SplittableRandom rng = new SplittableRandom(20270007L);
    CoupledSwerveAccelLimiter limiter =
        new CoupledSwerveAccelLimiter(CoupledSwerveAccelLimiter.Config.defaultSwerve());

    for (int i = 0; i < 500; i++) {
      double vx = rng.nextDouble(-6.0, 6.0);
      double vy = rng.nextDouble(-6.0, 6.0);
      double omega = rng.nextDouble(-8.0, 8.0);
      ChassisVelocities out = limiter.limit(new ChassisVelocities(vx, vy, omega), 0.02);
      assertTrue(Double.isFinite(out.vx) && Double.isFinite(out.vy) && Double.isFinite(out.omega));
    }

    Translation2d a = new Translation2d(0.0, 0.0);
    Translation2d b = new Translation2d(3.0, 0.0);
    Translation2d c = new Translation2d(3.0, 3.0);
    List<WaypointProfile> profiles = AutoHandoffGenerator.generate(List.of(a, b, c), 4.8, 7.0, 0.9);
    assertEquals(3, profiles.size());
    for (WaypointProfile p : profiles) {
      assertTrue(p.handoffRadiusMeters() >= AutoHandoffGenerator.MIN_AUTO_RADIUS_METERS);
      assertTrue(p.maxCornerSpeedMps() > 0.0 && p.maxCornerSpeedMps() <= 4.8 * 0.9 + 1e-9);
    }
  }
}
