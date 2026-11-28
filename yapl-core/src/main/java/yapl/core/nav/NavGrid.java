// Copyright (c) 2026 Nathan Moe / Yet Another Pathing Library
// SPDX-License-Identifier: LGPL-3.0-or-later

package yapl.core.nav;

import java.util.BitSet;
import java.util.Objects;
import org.wpilib.math.geometry.Translation2d;

/**
 * Compact flat-BitSet 2D occupancy grid with static field obstacles and fast dynamic circle
 * stamping.
 */
public final class NavGrid {
  private final double fieldLengthMeters;
  private final double fieldWidthMeters;
  private final double cellSizeMeters;
  private final int cols;
  private final int rows;
  private final BitSet staticBlocked;
  private final BitSet dynamicBlocked;

  public NavGrid(double fieldLengthMeters, double fieldWidthMeters, double cellSizeMeters) {
    if (!Double.isFinite(fieldLengthMeters) || fieldLengthMeters <= 0.0) {
      throw new IllegalArgumentException("fieldLengthMeters must be positive");
    }
    if (!Double.isFinite(fieldWidthMeters) || fieldWidthMeters <= 0.0) {
      throw new IllegalArgumentException("fieldWidthMeters must be positive");
    }
    if (!Double.isFinite(cellSizeMeters) || cellSizeMeters <= 0.0) {
      throw new IllegalArgumentException("cellSizeMeters must be positive");
    }
    this.fieldLengthMeters = fieldLengthMeters;
    this.fieldWidthMeters = fieldWidthMeters;
    this.cellSizeMeters = cellSizeMeters;
    this.cols = (int) Math.ceil(fieldLengthMeters / cellSizeMeters);
    this.rows = (int) Math.ceil(fieldWidthMeters / cellSizeMeters);
    this.staticBlocked = new BitSet(cols * rows);
    this.dynamicBlocked = new BitSet(cols * rows);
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
    if (col < 0 || col >= cols || row < 0 || row >= rows) {
      return true;
    }
    int idx = row * cols + col;
    return staticBlocked.get(idx) || dynamicBlocked.get(idx);
  }

  public int worldToCol(double x) {
    return (int) Math.floor(x / cellSizeMeters);
  }

  public int worldToRow(double y) {
    return (int) Math.floor(y / cellSizeMeters);
  }

  public int clampCol(int col) {
    return Math.clamp(col, 0, cols - 1);
  }

  public int clampRow(int row) {
    return Math.clamp(row, 0, rows - 1);
  }

  public double colToWorldX(int col) {
    return (col + 0.5) * cellSizeMeters;
  }

  public double rowToWorldY(int row) {
    return (row + 0.5) * cellSizeMeters;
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
