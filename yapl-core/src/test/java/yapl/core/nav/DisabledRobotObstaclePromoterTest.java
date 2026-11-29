// Copyright (c) 2026 Nathan Moe / Yet Another Pathing Library
// SPDX-License-Identifier: LGPL-3.0-or-later

package yapl.core.nav;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertThrows;
import static org.junit.jupiter.api.Assertions.assertTrue;

import org.junit.jupiter.api.Test;
import org.wpilib.math.geometry.Translation2d;

class DisabledRobotObstaclePromoterTest {

  @Test
  void promoteInflatesMinkowskiRadiusAndDemoteClearsGrid() {
    NavGrid grid = new NavGrid(10.0, 8.0, 0.25);
    DisabledRobotObstaclePromoter promoter = new DisabledRobotObstaclePromoter(0.45, 0.10);

    DisabledRobotObstaclePromoter.PromotedObstacle obs =
        promoter.promote("opp-254", new Translation2d(5.0, 4.0), 0.45);
    assertEquals(1.00, obs.inflatedRadiusMeters(), 1e-9);

    grid.clearDynamicObstacles();
    promoter.stampIntoNavGrid(grid);
    assertTrue(grid.isBlocked(grid.worldToCol(5.0), grid.worldToRow(4.0)));
    assertTrue(grid.isBlocked(grid.worldToCol(5.8), grid.worldToRow(4.0)));
    assertFalse(grid.isBlocked(grid.worldToCol(8.0), grid.worldToRow(4.0)));

    assertTrue(promoter.demote("opp-254"));
    grid.clearDynamicObstacles();
    promoter.stampIntoNavGrid(grid);
    assertFalse(grid.isBlocked(grid.worldToCol(5.0), grid.worldToRow(4.0)));
  }

  @Test
  void rejectsNonFinitePositionOrInvalidRadius() {
    DisabledRobotObstaclePromoter promoter = new DisabledRobotObstaclePromoter(0.45, 0.10);
    assertThrows(
        IllegalArgumentException.class,
        () -> promoter.promote("opp-1", new Translation2d(Double.NaN, 1.0), 0.45));
    assertThrows(
        IllegalArgumentException.class,
        () -> promoter.promote("opp-1", new Translation2d(1.0, 1.0), 0.0));
  }
}
