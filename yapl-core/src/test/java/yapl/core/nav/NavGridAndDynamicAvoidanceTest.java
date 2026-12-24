// Copyright (c) 2026 Yet Another Software Suite
// SPDX-License-Identifier: LGPL-3.0-or-later

package yapl.core.nav;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;

import java.util.List;
import java.util.Optional;
import org.junit.jupiter.api.Test;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.math.kinematics.ChassisVelocities;
import yapl.core.safety.AttcCbfSafetyFilter;

class NavGridAndDynamicAvoidanceTest {

  @Test
  void snapToNearestWalkableEscapesStaticObstacleInflationBand() {
    NavGrid grid = new NavGrid(16.54, 8.21, 0.25);
    grid.addStaticRect(3.07, -0.495, 4.27, 0.705, 0.40);

    Translation2d insideHub = new Translation2d(3.67, 0.105);
    assertTrue(
        grid.isBlocked(grid.worldToCol(insideHub.getX()), grid.worldToRow(insideHub.getY())));

    Optional<Translation2d> snapped = grid.snapToNearestWalkable(insideHub);
    assertTrue(snapped.isPresent(), "Must find a walkable cell outside the Hub inflation band");
    int c = grid.worldToCol(snapped.get().getX());
    int r = grid.worldToRow(snapped.get().getY());
    assertFalse(grid.isBlocked(c, r), "Snapped cell must be walkable");
  }

  @Test
  void sealNarrowGapsClosesImpassableWallPocketWhilePreservingWideTrench() {
    NavGrid grid = new NavGrid(16.54, 8.21, 0.25);
    // Tower obstacle leaving a narrow 0.50 m pocket to the x=8.27 wall (impassable for a 0.90 m
    // robot)
    grid.addStaticRect(6.97, -0.895, 7.72, 0.905, 0.0);
    // Hub obstacle leaving a wide 2.0 m Trench corridor to the y=-4.105 wall
    grid.addStaticRect(3.07, -1.895, 4.27, 0.705, 0.0);

    int sealed = grid.sealNarrowGaps(0.90);
    assertTrue(sealed > 0, "Narrow 0.50 m behind-Tower pocket must be sealed");
    assertTrue(
        grid.isStaticBlocked(grid.worldToCol(8.02), grid.worldToRow(0.105)),
        "Cell inside behind-Tower pocket must be sealed");
    assertFalse(
        grid.isStaticBlocked(grid.worldToCol(3.67), grid.worldToRow(-3.095)),
        "Wide 2.0 m Trench corridor must remain open");
  }

  @Test
  void findPathWithStaticFallbackRoutesAroundShortDetourAndPushesThroughExcessiveDetour() {
    NavGrid grid = new NavGrid(16.54, 8.21, 0.25);
    BitSetThetaStarPathfinder pathfinder = new BitSetThetaStarPathfinder(grid);

    // Stamp a defender directly on the straight line from start to goal
    grid.addDynamicCircle(new Translation2d(2.27, 0.105), 1.4);

    Translation2d start = new Translation2d(6.27, 0.105);
    Translation2d goal = new Translation2d(-1.73, 0.105);

    // Generous detour budget (5.0 m): routes smoothly around the defender
    DynamicAvoidanceConfig generous =
        DynamicAvoidanceConfig.builder().maxDetourOverheadMeters(5.0).build();
    Optional<List<Translation2d>> around =
        pathfinder.findPathWithStaticFallback(start, goal, generous);
    assertTrue(around.isPresent());
    double aroundLen = BitSetThetaStarPathfinder.polylineLength(around.get());
    assertTrue(
        aroundLen > 8.2,
        "Generous detour budget should curve around defender, got len=" + aroundLen);

    // Tight detour budget (0.3 m): pushes straight through along static shortest path
    DynamicAvoidanceConfig aggressive =
        DynamicAvoidanceConfig.builder().maxDetourOverheadMeters(0.3).build();
    Optional<List<Translation2d>> pushThrough =
        pathfinder.findPathWithStaticFallback(start, goal, aggressive);
    assertTrue(pushThrough.isPresent());
    double pushLen = BitSetThetaStarPathfinder.polylineLength(pushThrough.get());
    assertEquals(8.0, pushLen, 0.05, "Excessive detour should fall back to static shortest path");
  }

  @Test
  void findPathWithStaticFallbackNeverCutsThroughHubWhenDynamicObstaclesBlockCorridor() {
    NavGrid grid = new NavGrid(16.54, 8.21, 0.25);
    grid.addStaticRect(3.07, -0.495, 4.27, 0.705, 0.36);
    // Block all remaining y lanes with dynamic circles so dynamic search fails completely
    for (double y = 3.605; y >= -3.695; y -= 1.0) {
      grid.addDynamicCircle(new Translation2d(3.67, y), 0.75);
    }

    BitSetThetaStarPathfinder pathfinder = new BitSetThetaStarPathfinder(grid);
    Optional<List<Translation2d>> path =
        pathfinder.findPathWithStaticFallback(
            new Translation2d(5.77, 0.105), new Translation2d(1.27, 0.105));
    assertTrue(path.isPresent(), "Static fallback must still return a Hub-safe path");
    assertTrue(
        path.get().size() >= 3,
        "Static fallback must route around the Hub rather than returning a 2-point straight line");
  }

  @Test
  void dynamicAvoidanceConfigDefaultsAndBuilderOverridesValidateCleanly() {
    DynamicAvoidanceConfig def = DynamicAvoidanceConfig.defaults();
    assertEquals(2.8, def.maxDetourOverheadMeters(), 1e-9);
    assertTrue(def.avoidAllies());
    assertEquals(0.58, def.robotInflationMeters(), 1e-9);
    assertEquals(0.25, def.replanCooldownSec(), 1e-9);

    DynamicAvoidanceConfig custom =
        def.toBuilder().maxDetourOverheadMeters(1.5).avoidAllies(false).build();
    assertEquals(1.5, custom.maxDetourOverheadMeters(), 1e-9);
    assertFalse(custom.avoidAllies());
    assertEquals(0.58, custom.robotInflationMeters(), 1e-9);
  }

  @Test
  void attcCbfSoftYieldSlidesTangentiallyInsteadOfFreezingOnDefenderPinch() {
    Translation2d ego = new Translation2d(5.0, 4.0);
    ChassisVelocities desired = new ChassisVelocities(3.5, 0.2, 0.0);
    // Defender positioned head-on inside the reachability tube
    List<AttcCbfSafetyFilter.AdversarialObstacle> obstacles =
        List.of(
            new AttcCbfSafetyFilter.AdversarialObstacle(
                new Translation2d(5.60, 4.0), -0.5, 0.0, 0.65, 2.0, 0.05));

    AttcCbfSafetyFilter strict = new AttcCbfSafetyFilter(1.10, 0.20, 4.2);
    ChassisVelocities strictOut = strict.filter(ego, desired, obstacles);

    AttcCbfSafetyFilter soft = AttcCbfSafetyFilter.softYieldDefaults(4.2);
    ChassisVelocities softOut = soft.filter(ego, desired, obstacles);

    double softSpeed = Math.hypot(softOut.vx, softOut.vy);
    assertTrue(
        softSpeed >= 0.8,
        "Soft-yield CBF must preserve tangential slide speed instead of freezing, got "
            + softSpeed);
    assertTrue(
        Math.abs(softOut.vy) > Math.abs(strictOut.vy),
        "Soft-yield CBF should produce stronger lateral evasion than strict mode");
  }
}
