// Copyright (c) 2026 Nathan Moe / Yet Another Pathing Library
// SPDX-License-Identifier: LGPL-3.0-or-later

package yapl.core;

import static org.junit.jupiter.api.Assertions.assertTrue;

import java.util.List;
import org.junit.jupiter.api.Test;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.math.kinematics.ChassisVelocities;
import yapl.core.control.CoupledSwerveAccelLimiter;
import yapl.core.nav.BoundedPathCache;

final class YaplConcurrencyAndLatencyBudgetTest {

  @Test
  void hotPathAccelLimiterAndPathCacheStayWellUnder50HzLoopBudget() {
    CoupledSwerveAccelLimiter limiter =
        new CoupledSwerveAccelLimiter(CoupledSwerveAccelLimiter.Config.defaultSwerve());
    BoundedPathCache cache = new BoundedPathCache(120, 0.8);
    Translation2d start = new Translation2d(1.0, 2.0);
    Translation2d goal = new Translation2d(9.0, 5.0);
    cache.put(start, goal, List.of(start, goal), 1L);

    // Warm up JIT
    for (int i = 0; i < 5_000; i++) {
      limiter.limit(new ChassisVelocities(3.5, 1.0, 0.5), 0.02);
      cache.lookup(start, goal, 1L);
    }

    long t0 = System.nanoTime();
    int iters = 50_000;
    for (int i = 0; i < iters; i++) {
      ChassisVelocities v = limiter.limit(new ChassisVelocities(4.0, -1.5, 0.8), 0.02);
      assertTrue(Double.isFinite(v.vx));
      assertTrue(cache.lookup(start, goal, 1L).isPresent());
    }
    long elapsedNs = System.nanoTime() - t0;
    double avgMicros = (elapsedNs / 1000.0) / iters;
    // Must stay far below 500 us/op (0.5 ms) so 20 ms SystemCore loops have ample headroom.
    assertTrue(avgMicros < 500.0, "Hot path exceeded latency budget: " + avgMicros + " us/op");
  }
}
