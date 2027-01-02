// Copyright (c) 2026 Yet Another Software Suite
// SPDX-License-Identifier: LGPL-3.0-or-later

package yapl.core.nav;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

import java.util.List;
import org.junit.jupiter.api.Test;
import org.wpilib.math.geometry.Translation2d;

/** Long match and simulation runs must not grow {@link BoundedPathCache} past its limit. */
final class BoundedPathCacheSoakTest {
  private static final int LOOPS = 20_000;
  private static final Translation2d GOAL = new Translation2d(10.0, 5.0);

  private static Translation2d start(int i) {
    return new Translation2d(i, 0.0);
  }

  @Test
  void distinctQueriesInOneEpochStayBoundedAndKeepTheNewest() {
    int max = 16;
    BoundedPathCache cache = new BoundedPathCache(max, 0.1);
    for (int i = 0; i < LOOPS; i++) {
      cache.put(start(i), GOAL, List.of(start(i), GOAL), 1L);
      assertEquals(Math.min(i + 1, max), cache.size());
    }
    assertTrue(cache.lookup(start(LOOPS - max - 1), GOAL, 1L).isEmpty());
    for (int i = LOOPS - max; i < LOOPS; i++) {
      assertEquals(List.of(start(i), GOAL), cache.lookup(start(i), GOAL, 1L).orElseThrow());
    }
  }

  @Test
  void changingObstacleEpochsDoNotAccumulate() {
    int max = 4;
    int perEpoch = 6;
    BoundedPathCache cache = new BoundedPathCache(max, 0.1);
    for (int i = 0; i < LOOPS; i++) {
      long epoch = i / perEpoch;
      cache.put(start(i), GOAL, List.of(start(i), GOAL), epoch);
      assertEquals(Math.min(i % perEpoch + 1, max), cache.size());
    }
  }
}
