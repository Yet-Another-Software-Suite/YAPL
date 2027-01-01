// Copyright (c) 2026 Yet Another Software Suite
// SPDX-License-Identifier: LGPL-3.0-or-later

package yapl.core.nav;

import java.util.Iterator;
import java.util.LinkedHashMap;
import java.util.List;
import java.util.Map;
import java.util.Optional;
import org.wpilib.math.geometry.Translation2d;

/**
 * FRC 254-inspired bounded LRU pathfinder query cache (default 120 entries, 0.8 m tolerance) with
 * automatic obstacle-epoch invalidation.
 */
public final class BoundedPathCache {
  public static final int DEFAULT_MAX_ENTRIES = 120;
  public static final double DEFAULT_TOLERANCE_METERS = 0.8;

  private record Entry(
      Translation2d start, Translation2d goal, List<Translation2d> path, long obstacleEpoch) {}

  private final int maxEntries;
  private final double toleranceMeters;
  private LinkedHashMap<Long, Entry> entries = newAccessOrderMap();
  private long nextKey = 1L;
  private long activeEpoch = 0L;

  public BoundedPathCache() {
    this(DEFAULT_MAX_ENTRIES, DEFAULT_TOLERANCE_METERS);
  }

  public BoundedPathCache(int maxEntries, double toleranceMeters) {
    if (maxEntries <= 0) {
      throw new IllegalArgumentException("maxEntries must be positive");
    }
    if (!Double.isFinite(toleranceMeters) || toleranceMeters < 0.0) {
      throw new IllegalArgumentException("toleranceMeters must be non-negative");
    }
    this.maxEntries = maxEntries;
    this.toleranceMeters = toleranceMeters;
  }

  /** Invalidates all cached paths in O(1) when the obstacle map changes. */
  public void setObstacleEpoch(long epoch) {
    if (epoch != activeEpoch) {
      // Swap rather than clear(), which visits every slot of the table.
      entries = newAccessOrderMap();
      activeEpoch = epoch;
    }
  }

  /** Looks up a cached path matching {@code start} and {@code goal} within tolerance. */
  public Optional<List<Translation2d>> lookup(
      Translation2d start, Translation2d goal, long obstacleEpoch) {
    if (start == null || goal == null) {
      return Optional.empty();
    }
    setObstacleEpoch(obstacleEpoch);
    Long matchedKey = null;
    for (Map.Entry<Long, Entry> e : entries.entrySet()) {
      Entry val = e.getValue();
      if (val.start().getDistance(start) <= toleranceMeters
          && val.goal().getDistance(goal) <= toleranceMeters) {
        matchedKey = e.getKey();
        break;
      }
    }
    if (matchedKey != null) {
      // Calling get() refreshes access-order LRU position (entrySet iteration does not).
      Entry hit = entries.get(matchedKey);
      return hit != null ? Optional.of(hit.path()) : Optional.empty();
    }
    return Optional.empty();
  }

  /** Stores an immutable path in the bounded LRU cache. */
  public void put(
      Translation2d start, Translation2d goal, List<Translation2d> path, long obstacleEpoch) {
    if (start == null || goal == null || path == null || path.isEmpty()) {
      return;
    }
    setObstacleEpoch(obstacleEpoch);
    entries.put(nextKey++, new Entry(start, goal, List.copyOf(path), obstacleEpoch));
    while (entries.size() > maxEntries) {
      Iterator<Long> it = entries.keySet().iterator();
      if (it.hasNext()) {
        it.next();
        it.remove();
      }
    }
  }

  public int size() {
    return entries.size();
  }

  public void clear() {
    entries.clear();
  }

  private static LinkedHashMap<Long, Entry> newAccessOrderMap() {
    return new LinkedHashMap<>(16, 0.75f, true);
  }
}
