// Copyright (c) 2026 Nathan Moe / Yet Another Pathing Library
// SPDX-License-Identifier: LGPL-3.0-or-later

package yapl.core.nav;

import java.util.ArrayList;
import java.util.Arrays;
import java.util.Collections;
import java.util.List;
import java.util.Objects;
import java.util.Optional;
import org.wpilib.math.geometry.Translation2d;

/**
 * Any-angle Theta* pathfinder backed by reusable primitive arrays over a flat {@link NavGrid}.
 *
 * <p>Thread safety: instances are single-threaded and must not be called concurrently with each
 * other or with concurrent mutations to the backing {@link NavGrid}.
 */
public final class BitSetThetaStarPathfinder implements Pathfinder {
  private static final int[] DX = {-1, 0, 1, -1, 1, -1, 0, 1};
  private static final int[] DY = {-1, -1, -1, 0, 0, 1, 1, 1};

  private final NavGrid grid;
  private final int totalCells;
  private final double[] gScore;
  private final int[] parent;
  private final int[] closedStamp;
  private int[] heapNodes;
  private double[] heapPriority;
  private int searchStamp = 1;

  public BitSetThetaStarPathfinder(NavGrid grid) {
    this.grid = Objects.requireNonNull(grid, "grid must not be null");
    this.totalCells = grid.getCols() * grid.getRows();
    this.gScore = new double[totalCells];
    this.parent = new int[totalCells];
    this.closedStamp = new int[totalCells];
    int initialHeapCapacity = Math.max(16, totalCells * 4 + 16);
    this.heapNodes = new int[initialHeapCapacity];
    this.heapPriority = new double[initialHeapCapacity];
  }

  @Override
  public void warmup() {
    findPath(
        new Translation2d(grid.getCellSizeMeters(), grid.getCellSizeMeters()),
        new Translation2d(
            grid.getFieldLengthMeters() - grid.getCellSizeMeters(),
            grid.getFieldWidthMeters() - grid.getCellSizeMeters()));
  }

  @Override
  public Optional<List<Translation2d>> findPath(Translation2d start, Translation2d goal) {
    Objects.requireNonNull(start, "start must not be null");
    Objects.requireNonNull(goal, "goal must not be null");

    int cols = grid.getCols();
    int startCol = grid.clampCol(grid.worldToCol(start.getX()));
    int startRow = grid.clampRow(grid.worldToRow(start.getY()));
    int goalCol = grid.clampCol(grid.worldToCol(goal.getX()));
    int goalRow = grid.clampRow(grid.worldToRow(goal.getY()));

    if (grid.isBlocked(goalCol, goalRow)) {
      return Optional.empty();
    }

    int startIdx = startRow * cols + startCol;
    int goalIdx = goalRow * cols + goalCol;

    if (startIdx == goalIdx || hasLineOfSight(startCol, startRow, goalCol, goalRow)) {
      return Optional.of(List.of(start, goal));
    }

    searchStamp++;
    if (searchStamp == Integer.MAX_VALUE) {
      Arrays.fill(closedStamp, 0);
      searchStamp = 1;
    }
    Arrays.fill(gScore, Double.POSITIVE_INFINITY);

    gScore[startIdx] = 0.0;
    parent[startIdx] = startIdx;

    int heapSize = 0;
    heapSize = heapPush(heapSize, startIdx, hypot(startCol - goalCol, startRow - goalRow));

    while (heapSize > 0) {
      int current = heapNodes[0];
      heapSize = heapPop(heapSize);

      if (closedStamp[current] == searchStamp) {
        continue;
      }
      closedStamp[current] = searchStamp;

      if (current == goalIdx) {
        return Optional.of(reconstruct(start, goal, startIdx, goalIdx));
      }

      int cc = current % cols;
      int cr = current / cols;
      int pIdx = parent[current];
      int pc = pIdx % cols;
      int pr = pIdx / cols;

      for (int dir = 0; dir < 8; dir++) {
        int nc = cc + DX[dir];
        int nr = cr + DY[dir];
        if (grid.isBlocked(nc, nr)) {
          continue;
        }
        if (DX[dir] != 0
            && DY[dir] != 0
            && (grid.isBlocked(cc + DX[dir], cr) || grid.isBlocked(cc, cr + DY[dir]))) {
          continue;
        }
        int nIdx = nr * cols + nc;
        if (closedStamp[nIdx] == searchStamp) {
          continue;
        }

        double candidateG;
        int candidateParent;
        if (hasLineOfSight(pc, pr, nc, nr)) {
          candidateG = gScore[pIdx] + hypot(nc - pc, nr - pr);
          candidateParent = pIdx;
        } else {
          candidateG = gScore[current] + hypot(nc - cc, nr - cr);
          candidateParent = current;
        }

        if (candidateG < gScore[nIdx]) {
          gScore[nIdx] = candidateG;
          parent[nIdx] = candidateParent;
          double f = candidateG + hypot(goalCol - nc, goalRow - nr);
          heapSize = heapPush(heapSize, nIdx, f);
        }
      }
    }

    return Optional.empty();
  }

  private List<Translation2d> reconstruct(
      Translation2d start, Translation2d goal, int startIdx, int goalIdx) {
    int cols = grid.getCols();
    List<Translation2d> reversed = new ArrayList<>();
    reversed.add(goal);
    int curr = parent[goalIdx];
    int guard = 0;
    while (curr != startIdx && guard++ < totalCells) {
      reversed.add(new Translation2d(grid.colToWorldX(curr % cols), grid.rowToWorldY(curr / cols)));
      curr = parent[curr];
    }
    reversed.add(start);
    Collections.reverse(reversed);
    return reversed;
  }

  private boolean hasLineOfSight(int x0, int y0, int x1, int y1) {
    int dx = Math.abs(x1 - x0);
    int dy = Math.abs(y1 - y0);
    int sx = x0 < x1 ? 1 : -1;
    int sy = y0 < y1 ? 1 : -1;
    int err = dx - dy;

    int cx = x0;
    int cy = y0;
    while (true) {
      if (grid.isBlocked(cx, cy)) {
        return false;
      }
      if (cx == x1 && cy == y1) {
        return true;
      }
      int e2 = 2 * err;
      boolean stepX = e2 > -dy;
      boolean stepY = e2 < dx;
      if (stepX && stepY) {
        // Prevent cutting diagonally between two touching blocked orthogonal cells.
        if (grid.isBlocked(cx + sx, cy) || grid.isBlocked(cx, cy + sy)) {
          return false;
        }
      }
      if (stepX) {
        err -= dy;
        cx += sx;
      }
      if (stepY) {
        err += dx;
        cy += sy;
      }
    }
  }

  private static double hypot(int dx, int dy) {
    return Math.sqrt((double) dx * dx + (double) dy * dy);
  }

  private void ensureHeapCapacity(int needed) {
    if (needed <= heapNodes.length) {
      return;
    }
    int newCap = Math.max(needed, heapNodes.length * 2);
    heapNodes = Arrays.copyOf(heapNodes, newCap);
    heapPriority = Arrays.copyOf(heapPriority, newCap);
  }

  private int heapPush(int size, int node, double priority) {
    ensureHeapCapacity(size + 1);
    int i = size;
    while (i > 0) {
      int p = (i - 1) >>> 1;
      if (heapPriority[p] <= priority) {
        break;
      }
      heapNodes[i] = heapNodes[p];
      heapPriority[i] = heapPriority[p];
      i = p;
    }
    heapNodes[i] = node;
    heapPriority[i] = priority;
    return size + 1;
  }

  private int heapPop(int size) {
    int last = size - 1;
    int node = heapNodes[last];
    double priority = heapPriority[last];
    int i = 0;
    int half = last >>> 1;
    while (i < half) {
      int child = (i << 1) + 1;
      int right = child + 1;
      if (right < last && heapPriority[right] < heapPriority[child]) {
        child = right;
      }
      if (priority <= heapPriority[child]) {
        break;
      }
      heapNodes[i] = heapNodes[child];
      heapPriority[i] = heapPriority[child];
      i = child;
    }
    heapNodes[i] = node;
    heapPriority[i] = priority;
    return last;
  }
}
