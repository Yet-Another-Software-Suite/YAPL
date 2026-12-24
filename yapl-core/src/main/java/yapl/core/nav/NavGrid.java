// Copyright (c) 2026 Yet Another Software Suite
// SPDX-License-Identifier: LGPL-3.0-or-later

package yapl.core.nav;

import java.util.BitSet;
import java.util.Objects;
import java.util.Optional;
import org.wpilib.math.geometry.Translation2d;
import yapl.core.FieldCoordinateSystem;

/**
 * Compact flat-BitSet 2D occupancy grid with static field obstacles, narrow-gap sealing,
 * walkable-cell snapping, and fast dynamic circle stamping.
 */
public final class NavGrid {
  private final double fieldLengthMeters;
  private final double fieldWidthMeters;
  private final double cellSizeMeters;
  private final FieldCoordinateSystem coordinateSystem;
  private final double originXMeters;
  private final double originYMeters;
  private final int cols;
  private final int rows;
  private final BitSet staticBlocked;
  private final BitSet dynamicBlocked;

  /**
   * Creates a {@link FieldCoordinateSystem#CENTER_RED} navigation grid covering {@code [-L/2, +L/2]
   * x [-W/2, +W/2]}.
   */
  public NavGrid(double fieldLengthMeters, double fieldWidthMeters, double cellSizeMeters) {
    this(fieldLengthMeters, fieldWidthMeters, cellSizeMeters, FieldCoordinateSystem.CENTER_RED);
  }

  /**
   * Creates a navigation grid in the specified {@link FieldCoordinateSystem} ({@code CENTER_RED}
   * covers {@code [-L/2, +L/2] x [-W/2, +W/2]}; {@code BLUE_WALL} covers {@code [0, L] x [0, W]}).
   */
  public NavGrid(
      double fieldLengthMeters,
      double fieldWidthMeters,
      double cellSizeMeters,
      FieldCoordinateSystem coordinateSystem) {
    if (!Double.isFinite(fieldLengthMeters) || fieldLengthMeters <= 0.0) {
      throw new IllegalArgumentException("fieldLengthMeters must be positive");
    }
    if (!Double.isFinite(fieldWidthMeters) || fieldWidthMeters <= 0.0) {
      throw new IllegalArgumentException("fieldWidthMeters must be positive");
    }
    if (!Double.isFinite(cellSizeMeters) || cellSizeMeters <= 0.0) {
      throw new IllegalArgumentException("cellSizeMeters must be positive");
    }
    Objects.requireNonNull(coordinateSystem, "coordinateSystem must not be null");
    this.fieldLengthMeters = fieldLengthMeters;
    this.fieldWidthMeters = fieldWidthMeters;
    this.cellSizeMeters = cellSizeMeters;
    this.coordinateSystem = coordinateSystem;
    this.originXMeters = coordinateSystem.minX(fieldLengthMeters);
    this.originYMeters = coordinateSystem.minY(fieldWidthMeters);
    this.cols = (int) Math.ceil(fieldLengthMeters / cellSizeMeters);
    this.rows = (int) Math.ceil(fieldWidthMeters / cellSizeMeters);
    this.staticBlocked = new BitSet(cols * rows);
    this.dynamicBlocked = new BitSet(cols * rows);
  }

  /** Creates a {@code CENTER_RED} grid with the cells of a {@code BLUE_WALL} grid turned around. */
  private NavGrid(NavGrid blueWall) {
    this.fieldLengthMeters = blueWall.fieldLengthMeters;
    this.fieldWidthMeters = blueWall.fieldWidthMeters;
    this.cellSizeMeters = blueWall.cellSizeMeters;
    this.coordinateSystem = FieldCoordinateSystem.CENTER_RED;
    this.cols = blueWall.cols;
    this.rows = blueWall.rows;
    this.originXMeters = 0.5 * fieldLengthMeters - cols * cellSizeMeters;
    this.originYMeters = 0.5 * fieldWidthMeters - rows * cellSizeMeters;
    int cells = cols * rows;
    this.staticBlocked = new BitSet(cells);
    this.dynamicBlocked = new BitSet(cells);
    for (int i = blueWall.staticBlocked.nextSetBit(0);
        i >= 0;
        i = blueWall.staticBlocked.nextSetBit(i + 1)) {
      staticBlocked.set(cells - 1 - i);
    }
  }

  /**
   * Returns the static cells of this {@code BLUE_WALL} grid in {@code CENTER_RED}. Every cell covers
   * exactly the same part of the field as before. When the field is not a whole number of cells, the
   * partial cells therefore stay at the Red wall and the origin is slightly outside {@code -L/2}.
   */
  NavGrid blueWallToCenterRed() {
    if (coordinateSystem != FieldCoordinateSystem.BLUE_WALL) {
      throw new IllegalStateException("Grid is already " + coordinateSystem);
    }
    return new NavGrid(this);
  }

  public void setStaticCell(int col, int row, boolean blocked) {
    if (col < 0 || col >= cols || row < 0 || row >= rows) {
      return;
    }
    staticBlocked.set(row * cols + col, blocked);
  }

  public void addStaticRect(
      double minX, double minY, double maxX, double maxY, double inflationMeters) {
    if (!Double.isFinite(minX)
        || !Double.isFinite(minY)
        || !Double.isFinite(maxX)
        || !Double.isFinite(maxY)
        || !Double.isFinite(inflationMeters)) {
      throw new IllegalArgumentException("Rectangle coordinates and inflation must be finite");
    }
    if (minX > maxX || minY > maxY) {
      throw new IllegalArgumentException("Rectangle requires minX <= maxX and minY <= maxY");
    }
    double pad = Math.max(0.0, inflationMeters);
    int c0 = clampCol(worldToCol(minX - pad));
    int c1 = clampCol(worldToCol(maxX + pad));
    int r0 = clampRow(worldToRow(minY - pad));
    int r1 = clampRow(worldToRow(maxY + pad));
    for (int r = r0; r <= r1; r++) {
      int rowOffset = r * cols;
      staticBlocked.set(rowOffset + c0, rowOffset + c1 + 1);
    }
  }

  /**
   * Seals static free pockets or slits narrower than {@code minRobotWidthMeters} between static
   * obstacles and field walls (such as impassable pockets behind Towers) so pathfinders never
   * route a chassis into a dead-end wedge.
   *
   * @param minRobotWidthMeters minimum clear passage width in meters (&gt; 0)
   * @return number of static cells sealed
   */
  public int sealNarrowGaps(double minRobotWidthMeters) {
    if (!Double.isFinite(minRobotWidthMeters) || minRobotWidthMeters <= 0.0) {
      throw new IllegalArgumentException("minRobotWidthMeters must be finite and > 0");
    }
    int minFreeCells = Math.max(1, (int) Math.ceil(minRobotWidthMeters / cellSizeMeters));
    BitSet toSeal = new BitSet(cols * rows);

    // Seal horizontal free runs narrower than minFreeCells
    for (int r = 0; r < rows; r++) {
      int c = 0;
      while (c < cols) {
        while (c < cols && isStaticBlocked(c, r)) {
          c++;
        }
        int start = c;
        while (c < cols && !isStaticBlocked(c, r)) {
          c++;
        }
        int runLen = c - start;
        if (runLen > 0 && runLen < minFreeCells) {
          toSeal.set(r * cols + start, r * cols + c);
        }
      }
    }

    // Seal vertical free runs narrower than minFreeCells
    for (int c = 0; c < cols; c++) {
      int r = 0;
      while (r < rows) {
        while (r < rows && isStaticBlocked(c, r)) {
          r++;
        }
        int start = r;
        while (r < rows && !isStaticBlocked(c, r)) {
          r++;
        }
        int runLen = r - start;
        if (runLen > 0 && runLen < minFreeCells) {
          for (int rr = start; rr < r; rr++) {
            toSeal.set(rr * cols + c);
          }
        }
      }
    }

    int sealed = toSeal.cardinality();
    staticBlocked.or(toSeal);
    return sealed;
  }

  public void clearDynamicObstacles() {
    dynamicBlocked.clear();
  }

  public void addDynamicCircle(Translation2d center, double radiusMeters) {
    Objects.requireNonNull(center, "center must not be null");
    if (!Double.isFinite(radiusMeters) || radiusMeters <= 0.0) {
      return;
    }
    double rSq = radiusMeters * radiusMeters;
    int c0 = clampCol(worldToCol(center.getX() - radiusMeters));
    int c1 = clampCol(worldToCol(center.getX() + radiusMeters));
    int r0 = clampRow(worldToRow(center.getY() - radiusMeters));
    int r1 = clampRow(worldToRow(center.getY() + radiusMeters));
    for (int r = r0; r <= r1; r++) {
      double dy = rowToWorldY(r) - center.getY();
      double dySq = dy * dy;
      for (int c = c0; c <= c1; c++) {
        double dx = colToWorldX(c) - center.getX();
        if (dx * dx + dySq <= rSq) {
          dynamicBlocked.set(r * cols + c);
        }
      }
    }
  }

  public boolean isStaticBlocked(int col, int row) {
    if (col < 0 || col >= cols || row < 0 || row >= rows) {
      return true;
    }
    return staticBlocked.get(row * cols + col);
  }

  public boolean isBlocked(int col, int row) {
    return isBlocked(col, row, false);
  }

  public boolean isBlocked(int col, int row, boolean ignoreDynamic) {
    if (col < 0 || col >= cols || row < 0 || row >= rows) {
      return true;
    }
    int idx = row * cols + col;
    return ignoreDynamic
        ? staticBlocked.get(idx)
        : (staticBlocked.get(idx) || dynamicBlocked.get(idx));
  }

  /**
   * Snaps {@code point} to the nearest walkable cell center (considering both static and dynamic
   * obstacles). Returns {@code point} unchanged if its cell is already walkable.
   */
  public Optional<Translation2d> snapToNearestWalkable(Translation2d point) {
    return snapToNearestWalkable(point, false);
  }

  /**
   * Snaps {@code point} to the nearest walkable cell center, optionally ignoring dynamic obstacles.
   * Returns {@code point} unchanged if its cell is already walkable.
   */
  public Optional<Translation2d> snapToNearestWalkable(Translation2d point, boolean ignoreDynamic) {
    Objects.requireNonNull(point, "point must not be null");
    if (!Double.isFinite(point.getX()) || !Double.isFinite(point.getY())) {
      return Optional.empty();
    }
    int startCol = clampCol(worldToCol(point.getX()));
    int startRow = clampRow(worldToRow(point.getY()));
    if (!isBlocked(startCol, startRow, ignoreDynamic)) {
      return Optional.of(point);
    }

    int maxRadius = Math.max(cols, rows);
    double bestDistSq = Double.POSITIVE_INFINITY;
    int bestCol = -1;
    int bestRow = -1;

    for (int rad = 1; rad <= maxRadius; rad++) {
      int minC = Math.max(0, startCol - rad);
      int maxC = Math.min(cols - 1, startCol + rad);
      int minR = Math.max(0, startRow - rad);
      int maxR = Math.min(rows - 1, startRow + rad);

      for (int c = minC; c <= maxC; c++) {
        if (!isBlocked(c, minR, ignoreDynamic)) {
          double dSq = distSqToCell(point, c, minR);
          if (dSq < bestDistSq) {
            bestDistSq = dSq;
            bestCol = c;
            bestRow = minR;
          }
        }
        if (maxR != minR && !isBlocked(c, maxR, ignoreDynamic)) {
          double dSq = distSqToCell(point, c, maxR);
          if (dSq < bestDistSq) {
            bestDistSq = dSq;
            bestCol = c;
            bestRow = maxR;
          }
        }
      }
      for (int r = minR + 1; r < maxR; r++) {
        if (!isBlocked(minC, r, ignoreDynamic)) {
          double dSq = distSqToCell(point, minC, r);
          if (dSq < bestDistSq) {
            bestDistSq = dSq;
            bestCol = minC;
            bestRow = r;
          }
        }
        if (maxC != minC && !isBlocked(maxC, r, ignoreDynamic)) {
          double dSq = distSqToCell(point, maxC, r);
          if (dSq < bestDistSq) {
            bestDistSq = dSq;
            bestCol = maxC;
            bestRow = r;
          }
        }
      }
      if (bestCol >= 0) {
        return Optional.of(new Translation2d(colToWorldX(bestCol), rowToWorldY(bestRow)));
      }
    }
    return Optional.empty();
  }

  private double distSqToCell(Translation2d pt, int col, int row) {
    double dx = colToWorldX(col) - pt.getX();
    double dy = rowToWorldY(row) - pt.getY();
    return dx * dx + dy * dy;
  }

  public int worldToCol(double x) {
    return (int) Math.floor((x - originXMeters) / cellSizeMeters);
  }

  public int worldToRow(double y) {
    return (int) Math.floor((y - originYMeters) / cellSizeMeters);
  }

  public int clampCol(int col) {
    return Math.clamp(col, 0, cols - 1);
  }

  public int clampRow(int row) {
    return Math.clamp(row, 0, rows - 1);
  }

  public double colToWorldX(int col) {
    return originXMeters + (col + 0.5) * cellSizeMeters;
  }

  public double rowToWorldY(int row) {
    return originYMeters + (row + 0.5) * cellSizeMeters;
  }

  public FieldCoordinateSystem getCoordinateSystem() {
    return coordinateSystem;
  }

  /** Returns the X coordinate of the low edge of column 0. */
  public double getOriginXMeters() {
    return originXMeters;
  }

  /** Returns the Y coordinate of the low edge of row 0. */
  public double getOriginYMeters() {
    return originYMeters;
  }

  public int getCols() {
    return cols;
  }

  public int getRows() {
    return rows;
  }

  public double getCellSizeMeters() {
    return cellSizeMeters;
  }

  public double getFieldLengthMeters() {
    return fieldLengthMeters;
  }

  public double getFieldWidthMeters() {
    return fieldWidthMeters;
  }
}
