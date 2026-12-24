// Copyright (c) 2026 Yet Another Software Suite
// SPDX-License-Identifier: LGPL-3.0-or-later

package yapl.core.nav;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

import java.util.List;
import java.util.Optional;
import org.junit.jupiter.api.Test;
import org.wpilib.math.geometry.Translation2d;

class BitSetThetaStarPathfinderTest {
  @Test
  void findsDirectLineOfSightAndRoutesAroundStaticAndDynamicObstacles() {
    NavGrid grid = new NavGrid(16.54, 8.21, 0.20);
    grid.addStaticRect(-0.73, -2.095, 0.77, 2.105, 0.45);
    BitSetThetaStarPathfinder pf = new BitSetThetaStarPathfinder(grid);
    pf.warmup();

    Optional<List<Translation2d>> direct =
        pf.findPath(new Translation2d(7.27, 3.105), new Translation2d(3.27, 2.605));
    assertTrue(direct.isPresent());
    assertEquals(2, direct.get().size());

    Optional<List<Translation2d>> detour =
        pf.findPath(new Translation2d(5.27, 0.005), new Translation2d(-4.73, 0.005));
    assertTrue(detour.isPresent());
    assertTrue(detour.get().size() >= 3);

    grid.addDynamicCircle(new Translation2d(-4.73, 0.005), 0.6);
    assertTrue(
        pf.findPath(new Translation2d(5.27, 0.005), new Translation2d(-4.73, 0.005)).isEmpty());

    grid.clearDynamicObstacles();
    assertTrue(
        pf.findPath(new Translation2d(5.27, 0.005), new Translation2d(-4.73, 0.005)).isPresent());
  }
}
