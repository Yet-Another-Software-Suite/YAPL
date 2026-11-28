// Copyright (c) 2026 Nathan Moe / Yet Another Pathing Library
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
    grid.addStaticRect(4.0, 0.0, 4.5, 6.5, 0.2);
    grid.addStaticRect(8.0, 1.7, 8.5, 8.2, 0.2);
    grid.addStaticRect(12.0, 0.0, 12.5, 6.5, 0.2);

    BitSetThetaStarPathfinder pathfinder = new BitSetThetaStarPathfinder(grid);
    Optional<List<Translation2d>> route =
        pathfinder.findPath(new Translation2d(1.0, 1.0), new Translation2d(15.5, 1.0));

    assertTrue(route.isPresent(), "Theta* must find a route through multi-baffle corridors");
    assertTrue(route.get().size() >= 2);
  }
}
