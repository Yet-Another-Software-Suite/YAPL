// Copyright (c) 2026 Yet Another Software Suite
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
    double minX = grid.getOriginXMeters();
    double minY = grid.getOriginYMeters();
    double cell = grid.getCellSizeMeters();
    findPath(
        new Translation2d(minX + cell, minY + cell),
        new Translation2d(
            minX + grid.getFieldLengthMeters() - cell, minY + grid.getFieldWidthMeters() - cell));
  }

  @Override
  public Optional<List<Translation2d>> findPath(Translation2d start, Translation2d goal) {
    return findPathInternal(start, goal, false);
  }

  /**
   * Plans a path considering only static obstacles on the backing {@link NavGrid}, without
   * mutating or clearing any stamped dynamic obstacles.
   */
  public Optional<List<Translation2d>> findPathStaticOnly(Translation2d start, Translation2d goal) {
    return findPathInternal(start, goal, true);
  }

  /**
   * Plans a dynamic obstacle-avoiding path with walkable-cell snapping, detour-vs-push-through
   * arbitration, and a guaranteed static-obstacle-safe fallback using {@link
   * DynamicAvoidanceConfig#defaults()}.
   */
  public Optional<List<Translation2d>> findPathWithStaticFallback(
      Translation2d start, Translation2d goal) {
    return findPathWithStaticFallback(start, goal, DynamicAvoidanceConfig.defaults());
  }

  /**
   * Plans a dynamic obstacle-avoiding path with walkable-cell snapping and detour-vs-push-through
   * arbitration:
   *
   * <ol>
   *   <li>Snaps {@code start} and {@code goal} out of obstacle inflation bands via {@link
   *       NavGrid#snapToNearestWalkable(Translation2d, boolean)}.
   *   <li>Computes both the dynamic-avoiding path and the static-only shortest path without
   *       clearing dynamic obstacles on the grid.
   *   <li>If dynamic avoidance adds more than {@code config.maxDetourOverheadMeters()} of extra
   *       travel distance over the static shortest path (or if dynamic obstacles completely pinch
   *       the corridor), returns the static-only path instead of hesitating or cutting through
   *       static field structures.
   * </ol>
   */
  public Optional<List<Translation2d>> findPathWithStaticFallback(
      Translation2d start, Translation2d goal, DynamicAvoidanceConfig config) {
    Objects.requireNonNull(start, "start must not be null");
    Objects.requireNonNull(goal, "goal must not be null");
    Objects.requireNonNull(config, "config must not be null");

    Optional<Translation2d> staticStartOpt = grid.snapToNearestWalkable(start, true);
    Optional<Translation2d> staticGoalOpt = grid.snapToNearestWalkable(goal, true);
    if (staticStartOpt.isEmpty() || staticGoalOpt.isEmpty()) {
      return Optional.empty();
    }

    Optional<List<Translation2d>> staticPath =
        findPathInternal(staticStartOpt.get(), staticGoalOpt.get(), true);

    Optional<Translation2d> dynStartOpt = grid.snapToNearestWalkable(start, false);
    Optional<Translation2d> dynGoalOpt = grid.snapToNearestWalkable(goal, false);
    Optional<List<Translation2d>> dynamicPath =
        (dynStartOpt.isPresent() && dynGoalOpt.isPresent())
            ? findPathInternal(dynStartOpt.get(), dynGoalOpt.get(), false)
            : Optional.empty();

    if (dynamicPath.isPresent() && staticPath.isPresent()) {
      double dynLen = polylineLength(dynamicPath.get());
      double staticLen = polylineLength(staticPath.get());
      if (dynLen - staticLen <= config.maxDetourOverheadMeters()) {
        return dynamicPath;
      }
      return staticPath;
    }
    if (dynamicPath.isPresent()) {
      return dynamicPath;
    }
    return staticPath;
  }

  /** Computes total Euclidean length in meters of an ordered waypoint polyline. */
  public static double polylineLength(List<Translation2d> waypoints) {
    if (waypoints == null || waypoints.size() < 2) {
      return 0.0;
    }
    double total = 0.0;
    for (int i = 1; i < waypoints.size(); i++) {
      total += waypoints.get(i - 1).getDistance(waypoints.get(i));
    }
    return total;
  }

  private Optional<List<Translation2d>> findPathInternal(
      Translation2d start, Translation2d goal, boolean ignoreDynamic) {
    Objects.requireNonNull(start, "start must not be null");
    Objects.requireNonNull(goal, "goal must not be null");

    int cols = grid.getCols();
    int startCol = grid.clampCol(grid.worldToCol(start.getX()));
    int startRow = grid.clampRow(grid.worldToRow(start.getY()));
    int goalCol = grid.clampCol(grid.worldToCol(goal.getX()));
    int goalRow = grid.clampRow(grid.worldToRow(goal.getY()));

    if (grid.isBlocked(goalCol, goalRow, ignoreDynamic)) {
      return Optional.empty();
    }

    int startIdx = startRow * cols + startCol;
    int goalIdx = goalRow * cols + goalCol;

    if (startIdx == goalIdx
        || hasLineOfSight(startCol, startRow, goalCol, goalRow, ignoreDynamic)) {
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
        if (grid.isBlocked(nc, nr, ignoreDynamic)) {
          continue;
        }
        if (DX[dir] != 0
            && DY[dir] != 0
            && (grid.isBlocked(cc + DX[dir], cr, ignoreDynamic)
                || grid.isBlocked(cc, cr + DY[dir], ignoreDynamic))) {
          continue;
        }
        int nIdx = nr * cols + nc;
        if (closedStamp[nIdx] == searchStamp) {
          continue;
        }

        double candidateG;
        int candidateParent;
        if (hasLineOfSight(pc, pr, nc, nr, ignoreDynamic)) {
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

  private boolean hasLineOfSight(int x0, int y0, int x1, int y1, boolean ignoreDynamic) {
    int dx = Math.abs(x1 - x0);
    int dy = Math.abs(y1 - y0);
    int sx = x0 < x1 ? 1 : -1;
    int sy = y0 < y1 ? 1 : -1;
    int err = dx - dy;

    int cx = x0;
    int cy = y0;
    while (true) {
      if (grid.isBlocked(cx, cy, ignoreDynamic)) {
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
        if (grid.isBlocked(cx + sx, cy, ignoreDynamic)
            || grid.isBlocked(cx, cy + sy, ignoreDynamic)) {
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
