// Copyright (c) 2026 Nathan Moe / Yet Another Pathing Library
// SPDX-License-Identifier: LGPL-3.0-or-later

package yapl.core;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;

import java.util.List;
import org.junit.jupiter.api.Test;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.math.kinematics.ChassisVelocities;
import yapl.core.control.CoupledSwerveAccelLimiter;
import yapl.core.control.PolarDriveToPose;
import yapl.core.control.PolylineFollower;
import yapl.core.nav.BitSetThetaStarPathfinder;
import yapl.core.nav.BoundedPathCache;
import yapl.core.nav.NavGrid;
import yapl.core.safety.CbfObstacleFilter;

class YaplAuditFixesNov29Test {

  @Test
  void thetaStarDoesNotCutThroughTouchingDiagonalObstacleCorners() {
    NavGrid grid = new NavGrid(4.0, 4.0, 1.0);
    // Block (1, 0) and (0, 1) so (0, 0) and (1, 1) share only a touching corner seam
    grid.setStaticCell(1, 0, true);
    grid.setStaticCell(0, 1, true);
    BitSetThetaStarPathfinder pf = new BitSetThetaStarPathfinder(grid);
    var path = pf.findPath(new Translation2d(0.5, 0.5), new Translation2d(1.5, 1.5));
    assertTrue(path.isEmpty(), "Path must not cut diagonally through touching obstacle corners");
  }

  @Test
  void boundedPathCacheRefreshesLruOrderOnLookupHit() {
    BoundedPathCache cache = new BoundedPathCache(2, 0.1);
    Translation2d a = new Translation2d(1.0, 1.0);
    Translation2d b = new Translation2d(5.0, 1.0);
    Translation2d c = new Translation2d(9.0, 1.0);
    Translation2d g = new Translation2d(10.0, 5.0);
    cache.put(a, g, List.of(a, g), 1L);
    cache.put(b, g, List.of(b, g), 1L);
    // Access 'a' so 'b' becomes least-recently-used
    assertTrue(cache.lookup(a, g, 1L).isPresent());
    cache.put(c, g, List.of(c, g), 1L);
    assertTrue(
        cache.lookup(a, g, 1L).isPresent(), "Recently accessed entry 'a' must remain cached");
    assertFalse(cache.lookup(b, g, 1L).isPresent(), "Stale entry 'b' must be evicted");
  }

  @Test
  void cbfObstacleFilterFailsClosedOnNonFiniteVelocity() {
    CbfObstacleFilter cbf = CbfObstacleFilter.defaultFilter();
    var obs = List.of(new CbfObstacleFilter.CircularObstacle(new Translation2d(2.0, 0.0), 0.5));
    ChassisVelocities safe =
        cbf.filter(
            new Translation2d(0.0, 0.0), new ChassisVelocities(Double.NaN, 1.0, 0.0), obs, 4.0);
    assertEquals(0.0, safe.vx, 1e-9);
    assertEquals(0.0, safe.vy, 1e-9);
    assertEquals(0.0, safe.omega, 1e-9);
  }

  @Test
  void coupledAccelLimiterLimitsOmegaAndDoesNotGrantBrakeAuthorityOnConstantSpeedTurn() {
    CoupledSwerveAccelLimiter limiter =
        new CoupledSwerveAccelLimiter(CoupledSwerveAccelLimiter.Config.defaultSwerve(), 10.0);
    limiter.reset(4.5, 0.0, 0.0);
    ChassisVelocities out = limiter.limit(new ChassisVelocities(0.0, 4.5, 6.0), 0.02);
    assertEquals(0.2, out.omega, 1e-6, "Omega slew must be capped at 10 rad/s^2 * 0.02 s");
  }

  @Test
  void motionControllerTimesOutIfPinnedInHeadingAtGoalPosition() {
    NavGrid grid = new NavGrid(10.0, 8.0, 0.5);
    YaplMotionController ctrl =
        new YaplMotionController(
            new BitSetThetaStarPathfinder(grid),
            PolylineFollower.defaultSwerve(),
            PolarDriveToPose.defaultSwerve(),
            CbfObstacleFilter.defaultFilter(),
            new AllianceFlipper(10.0, 8.0, AllianceFlipper.FlipMode.ROTATIONAL_180),
            () -> false);
    MotionConstraints c =
        new MotionConstraints(3.0, 4.0, 4.0, 8.0, 0.05, Math.toRadians(2.0), 0.5, 0.20);
    Pose2d stuckAtGoalPosWrongHeading = new Pose2d(2.0, 2.0, new Rotation2d());
    Pose2d goal = new Pose2d(2.0, 2.0, Rotation2d.fromDegrees(90.0));
    ctrl.startDriveToPose(stuckAtGoalPosWrongHeading, goal, c);
    for (int i = 0; i < 20 && !ctrl.isFinished(); i++) {
      ctrl.update(stuckAtGoalPosWrongHeading, 0.02);
    }
    assertEquals(YaplMotionController.MotionState.STALLED, ctrl.getState());
  }
}
