// Copyright (c) 2026 Yet Another Software Suite
// SPDX-License-Identifier: LGPL-3.0-or-later

package yapl.core.nav;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertThrows;
import static org.junit.jupiter.api.Assertions.assertTrue;

import java.util.List;
import org.junit.jupiter.api.Test;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.math.kinematics.ChassisVelocities;
import yapl.core.FieldCoordinateSystem;

class NavGridFieldFrameTest {
  private static final double FIELD_L = 16.541;
  private static final double FIELD_W = 8.069;
  private static final double CELL = 0.20;

  /** A 1 m by 0.5 m obstacle near the Blue wall, off to one side. */
  private static final String OBSTACLE_FILE =
      """
      { %s "field_size": { "x": 16.541, "y": 8.069 }, "nodeSizeMeters": 0.2,
        "obstacles": [ { "minX": 1.05, "minY": 0.65, "maxX": 2.05, "maxY": 1.15 } ] }
      """;

  @Test
  void worldAndCellCoordinatesRoundTripAtCornersAndCenter() {
    NavGrid grid = new NavGrid(FIELD_L, FIELD_W, CELL);
    double inside = 0.01;
    double maxX = 0.5 * FIELD_L - inside;
    double maxY = 0.5 * FIELD_W - inside;

    assertCell(grid, -maxX, -maxY, 0, 0);
    assertCell(grid, maxX, -maxY, grid.getCols() - 1, 0);
    assertCell(grid, -maxX, maxY, 0, grid.getRows() - 1);
    assertCell(grid, maxX, maxY, grid.getCols() - 1, grid.getRows() - 1);
    assertCell(grid, 0.0, 0.0, 41, 20);

    for (int col = 0; col < grid.getCols(); col++) {
      assertEquals(col, grid.worldToCol(grid.colToWorldX(col)));
    }
    for (int row = 0; row < grid.getRows(); row++) {
      assertEquals(row, grid.worldToRow(grid.rowToWorldY(row)));
    }
  }

  private static void assertCell(NavGrid grid, double x, double y, int col, int row) {
    assertEquals(col, grid.worldToCol(x));
    assertEquals(row, grid.worldToRow(y));
    assertTrue(Math.abs(grid.colToWorldX(col) - x) <= 0.5 * CELL + 1e-9);
    assertTrue(Math.abs(grid.rowToWorldY(row) - y) <= 0.5 * CELL + 1e-9);
  }

  @Test
  void plansAcrossTheCenterLineAroundAnObstacleAtTheOrigin() {
    NavGrid grid = new NavGrid(FIELD_L, FIELD_W, CELL);
    grid.addStaticRect(-0.6, -1.2, 0.6, 1.2, 0.3);
    BitSetThetaStarPathfinder pathfinder = new BitSetThetaStarPathfinder(grid);
    pathfinder.warmup();
    Translation2d start = new Translation2d(6.0, 0.2);
    Translation2d goal = new Translation2d(-6.0, -0.3);

    List<Translation2d> path = pathfinder.findPath(start, goal).orElseThrow();
    assertEquals(start, path.get(0));
    assertEquals(goal, path.get(path.size() - 1));
    assertTrue(path.size() >= 3, "The straight line is blocked");
    for (int i = 1; i < path.size(); i++) {
      for (int s = 0; s <= 200; s++) {
        Translation2d p = path.get(i - 1).interpolate(path.get(i), s / 200.0);
        assertFalse(Math.abs(p.getX()) < 0.6 && Math.abs(p.getY()) < 1.2, "Entered the obstacle");
      }
    }
    assertTrue(BitSetThetaStarPathfinder.polylineLength(path) < 13.5);
  }

  @Test
  void fileWithoutMarkerBlocksExactlyTheSamePhysicalCells() {
    NavGrid blueWall = new NavGrid(FIELD_L, FIELD_W, CELL, FieldCoordinateSystem.BLUE_WALL);
    blueWall.addStaticRect(1.05, 0.65, 2.05, 1.15, 0.0);

    for (NavGrid loaded :
        List.of(
            NavGridJsonLoader.fromString(OBSTACLE_FILE.formatted("")),
            NavGridJsonLoader.fromString(
                OBSTACLE_FILE.formatted(""), FieldCoordinateSystem.BLUE_WALL))) {
      assertEquals(FieldCoordinateSystem.CENTER_RED, loaded.getCoordinateSystem());
      for (int col = 0; col < blueWall.getCols(); col++) {
        for (int row = 0; row < blueWall.getRows(); row++) {
          Translation2d center =
              FieldCoordinateSystem.blueWallToCenterRed(
                  new Translation2d(blueWall.colToWorldX(col), blueWall.rowToWorldY(row)),
                  FIELD_L,
                  FIELD_W);
          int loadedCol = loaded.worldToCol(center.getX());
          int loadedRow = loaded.worldToRow(center.getY());
          assertEquals(center.getX(), loaded.colToWorldX(loadedCol), 1e-9);
          assertEquals(center.getY(), loaded.rowToWorldY(loadedRow), 1e-9);
          assertEquals(
              blueWall.isStaticBlocked(col, row), loaded.isStaticBlocked(loadedCol, loadedRow));
        }
      }
    }
  }

  @Test
  void centerRedFileIsNotConverted() {
    for (NavGrid loaded :
        List.of(
            NavGridJsonLoader.fromString(
                OBSTACLE_FILE.formatted("\"fieldCoordinateSystem\": \"CENTER_RED\",")),
            NavGridJsonLoader.fromString(
                OBSTACLE_FILE.formatted(""), FieldCoordinateSystem.CENTER_RED))) {
      assertEquals(FieldCoordinateSystem.CENTER_RED, loaded.getCoordinateSystem());
      assertEquals(-0.5 * FIELD_L, loaded.getOriginXMeters(), 1e-9);
      assertTrue(loaded.isStaticBlocked(loaded.worldToCol(1.5), loaded.worldToRow(0.9)));
      assertFalse(loaded.isStaticBlocked(loaded.worldToCol(6.7705), loaded.worldToRow(3.1345)));
    }
    assertThrows(
        IllegalArgumentException.class,
        () ->
            NavGridJsonLoader.fromString(
                OBSTACLE_FILE.formatted("\"fieldCoordinateSystem\": \"CENTER_RED\","),
                FieldCoordinateSystem.BLUE_WALL));
  }

  /** The field is a whole number of cells, so both grids cover the field with the same cells. */
  @Test
  void dynamicFollowerEscapesToTheSamePhysicalPlaceInBothSystems() {
    double length = 16.0;
    double width = 8.0;
    Translation2d goal = new Translation2d(15.1, 6.1);
    for (double x : new double[] {2.6, 7.1, 9.1, 13.6}) {
      for (double y : new double[] {2.1, 5.6}) {
        Translation2d stuck = new Translation2d(x, y);
        DynamicPathFollower blueWall =
            new DynamicPathFollower(
                new NavGrid(length, width, 0.25, FieldCoordinateSystem.BLUE_WALL));
        DynamicPathFollower centered = new DynamicPathFollower(new NavGrid(length, width, 0.25));

        ChassisVelocities expected = escape(blueWall, stuck, goal);
        ChassisVelocities actual =
            escape(
                centered,
                FieldCoordinateSystem.blueWallToCenterRed(stuck, length, width),
                FieldCoordinateSystem.blueWallToCenterRed(goal, length, width));

        assertEquals(1, centered.getAlternatePathReplans());
        Translation2d target =
            FieldCoordinateSystem.centerRedToBlueWall(
                centered.getActiveWaypoints().getLast(), length, width);
        assertEquals(blueWall.getActiveWaypoints().getLast().getX(), target.getX(), 1e-9);
        assertEquals(blueWall.getActiveWaypoints().getLast().getY(), target.getY(), 1e-9);
        assertEquals(-expected.vx, actual.vx, 1e-9);
        assertEquals(-expected.vy, actual.vy, 1e-9);
      }
    }
  }

  private static ChassisVelocities escape(
      DynamicPathFollower follower, Translation2d stuck, Translation2d goal) {
    follower.computeVelocity(stuck, goal, List.of(), 0.0, false);
    return follower.computeVelocity(stuck, goal, List.of(), 1.0, false);
  }
}
