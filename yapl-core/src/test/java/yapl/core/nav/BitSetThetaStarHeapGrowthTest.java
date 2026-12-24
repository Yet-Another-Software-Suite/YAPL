// Copyright (c) 2026 Yet Another Software Suite
// SPDX-License-Identifier: LGPL-3.0-or-later

package yapl.core.nav;

import static org.junit.jupiter.api.Assertions.assertTrue;

import java.util.List;
import java.util.Optional;
import org.junit.jupiter.api.Test;
import org.wpilib.math.geometry.Translation2d;

class BitSetThetaStarHeapGrowthTest {
  @Test
  void findsPathThroughDenseObstacleCorridorsWithoutHeapOverflow() {
    NavGrid grid = new NavGrid(16.5, 8.2, 0.25);
    grid.addStaticRect(3.75, -2.4, 4.25, 4.1, 0.2);
    grid.addStaticRect(-0.25, -4.1, 0.25, 2.4, 0.2);
    grid.addStaticRect(-4.25, -2.4, -3.75, 4.1, 0.2);

    BitSetThetaStarPathfinder pathfinder = new BitSetThetaStarPathfinder(grid);
    Optional<List<Translation2d>> route =
        pathfinder.findPath(new Translation2d(7.25, 3.1), new Translation2d(-7.25, 3.1));

    assertTrue(route.isPresent(), "Theta* must find a route through multi-baffle corridors");
    assertTrue(route.get().size() >= 2);
  }
}
