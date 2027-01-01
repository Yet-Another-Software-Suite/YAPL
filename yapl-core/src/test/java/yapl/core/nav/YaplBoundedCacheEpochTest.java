// Copyright (c) 2026 Yet Another Software Suite
// SPDX-License-Identifier: LGPL-3.0-or-later

package yapl.core.nav;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertNotSame;
import static org.junit.jupiter.api.Assertions.assertTrue;

import java.lang.reflect.Field;
import java.util.List;
import java.util.Map;
import org.junit.jupiter.api.Test;
import org.wpilib.math.geometry.Translation2d;

class YaplBoundedCacheEpochTest {

  private static final Translation2d GOAL = new Translation2d(10.0, 5.0);
  private static final Translation2d A = new Translation2d(1.0, 1.0);
  private static final Translation2d B = new Translation2d(3.0, 1.0);
  private static final Translation2d C = new Translation2d(5.0, 1.0);
  private static final Translation2d D = new Translation2d(7.0, 1.0);

  private static void put(BoundedPathCache cache, Translation2d start, long epoch) {
    cache.put(start, GOAL, List.of(start, GOAL), epoch);
  }

  private static boolean hit(BoundedPathCache cache, Translation2d start, long epoch) {
    return cache.lookup(start, GOAL, epoch).isPresent();
  }

  @Test
  void lookupRefreshesRecencySoEvictionIsNotFifo() {
    BoundedPathCache cache = new BoundedPathCache(3, 0.1);
    put(cache, A, 1L);
    put(cache, B, 1L);
    put(cache, C, 1L);

    // FIFO would evict A next. Reading it makes B the least recently used.
    assertTrue(hit(cache, A, 1L));
    put(cache, D, 1L);

    assertEquals(3, cache.size());
    // Check the miss first: it does not change the recency order.
    assertTrue(cache.lookup(B, GOAL, 1L).isEmpty());
    assertTrue(hit(cache, A, 1L));
    assertTrue(hit(cache, C, 1L));
    assertTrue(hit(cache, D, 1L));
  }

  @Test
  void toleranceMatchAlsoRefreshesRecency() {
    BoundedPathCache cache = new BoundedPathCache(2, 0.5);
    put(cache, A, 1L);
    put(cache, B, 1L);

    assertTrue(hit(cache, new Translation2d(1.2, 1.1), 1L));
    put(cache, C, 1L);

    assertTrue(cache.lookup(B, GOAL, 1L).isEmpty());
    assertTrue(hit(cache, A, 1L));
  }

  @Test
  void epochChangeInvalidatesEveryEntry() {
    BoundedPathCache cache = new BoundedPathCache(3, 0.1);
    put(cache, A, 1L);
    put(cache, B, 1L);

    cache.setObstacleEpoch(2L);

    assertEquals(0, cache.size());
    assertTrue(cache.lookup(A, GOAL, 2L).isEmpty());
    assertTrue(cache.lookup(B, GOAL, 2L).isEmpty());
    // Going back to an old epoch must not bring old paths back.
    assertTrue(cache.lookup(A, GOAL, 1L).isEmpty());
  }

  @Test
  void repeatedEpochKeepsEntriesAndNewEpochAcceptsNewPaths() {
    BoundedPathCache cache = new BoundedPathCache(2, 0.1);
    put(cache, A, 1L);

    cache.setObstacleEpoch(1L);
    assertTrue(hit(cache, A, 1L));

    put(cache, B, 2L);
    assertEquals(1, cache.size());
    assertTrue(hit(cache, B, 2L));
  }

  @Test
  void epochInvalidationDoesNotVisitCachedEntries() throws ReflectiveOperationException {
    BoundedPathCache cache = new BoundedPathCache(3, 0.1);
    put(cache, A, 1L);
    put(cache, B, 1L);
    // Wall-clock timing is flaky, so check that the old map is dropped without being emptied.
    Field field = BoundedPathCache.class.getDeclaredField("entries");
    field.setAccessible(true);
    Map<?, ?> before = (Map<?, ?>) field.get(cache);

    cache.setObstacleEpoch(2L);

    assertNotSame(before, field.get(cache));
    assertEquals(2, before.size());
    assertEquals(0, cache.size());
  }

  @Test
  void putRejectsNullKeys() {
    BoundedPathCache cache = new BoundedPathCache(2, 0.1);
    put(cache, A, 1L);

    cache.put(null, GOAL, List.of(GOAL), 1L);
    cache.put(B, null, List.of(B), 1L);

    assertEquals(1, cache.size());
    assertTrue(hit(cache, A, 1L));
  }

  @Test
  void nullKeysNeitherMatchNorInvalidate() {
    BoundedPathCache cache = new BoundedPathCache(2, 0.1);
    put(cache, A, 1L);

    assertTrue(cache.lookup(null, GOAL, 2L).isEmpty());
    assertTrue(cache.lookup(A, null, 2L).isEmpty());
    cache.put(null, GOAL, List.of(GOAL), 2L);
    cache.put(A, null, List.of(A), 2L);

    assertEquals(1, cache.size());
    assertTrue(hit(cache, A, 1L));
  }
}
