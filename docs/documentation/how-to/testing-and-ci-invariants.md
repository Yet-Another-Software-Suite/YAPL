# How do I verify alliance-flip symmetry, swept clearance, and loop budgets in CI?

Use this guide to run automated property-based checks on your YAPL navigation stack before every event deploy.

## Before you start

This guide assumes you have a Gradle project with JUnit 5 and `yapl-core` configured (see [Install YAPL](../tutorials/install-yapl.md)).

## Add the three CI verification gates

{% stepper %}
{% step %}
### Verify `AllianceFlipper` involution across every `FlipMode`

An alliance flipper must always satisfy `flip(flip(pose)) == pose` and preserve Euclidean distances across `ROTATIONAL_180`, `MIRROR_X`, and `MIRROR_Y`.

```java
// Fragment: JUnit 5 property test (package first.robot)
import java.util.SplittableRandom;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import yapl.core.AllianceFlipper;
import yapl.core.AllianceFlipper.FlipMode;

SplittableRandom rng = new SplittableRandom(2027L);
for (FlipMode mode : FlipMode.values()) {
  AllianceFlipper flipper = new AllianceFlipper(16.54, 8.21, mode);
  Pose2d p =
      new Pose2d(
          rng.nextDouble(0.0, 16.54),
          rng.nextDouble(0.0, 8.21),
          Rotation2d.fromRadians(rng.nextDouble(-Math.PI, Math.PI)));
  Pose2d roundTrip = flipper.flip(flipper.flip(p));
}
```

**Check it:** Assert `roundTrip` matches `p` within `1e-9` across 1,000 random poses for every `FlipMode`.
{% endstep %}

{% step %}
### Sample generated paths every `0.02 m` for swept obstacle clearance

Verify `BitSetThetaStarPathfinder` never clips static field structures or dynamic opponent circles by stepping every `0.02 m` along each returned segment.

```java
// Fragment: verify path clearance on a NavGrid
import java.util.List;
import org.wpilib.math.geometry.Translation2d;
import yapl.core.nav.BitSetThetaStarPathfinder;
import yapl.core.nav.NavGrid;

NavGrid grid = new NavGrid(16.54, 8.21, 0.20);
grid.addStaticRect(4.5, 2.5, 5.5, 5.5, 0.45);
BitSetThetaStarPathfinder pathfinder = new BitSetThetaStarPathfinder(grid);
List<Translation2d> path =
    pathfinder.findPath(new Translation2d(1.5, 4.0), new Translation2d(10.5, 4.0)).orElseThrow();
```

**Check it:** Confirm `path` is non-empty and every interpolated point along every segment stays outside `(4.5, 2.5) - (5.5, 5.5)`.
{% endstep %}

{% step %}
### Guard SystemCore 50 Hz hot-path latency

Benchmark `CoupledSwerveAccelLimiter.limit(...)` and `BoundedPathCache.lookup(...)` over 50,000 warmed iterations to catch accidental allocations or O(N^2) regressions before deploying to SystemCore.

```java
// Fragment: warm-JVM timing check
long t0 = System.nanoTime();
// Run 50,000 iterations of limiter.limit(...) and cache.lookup(...)
double avgMicros = ((System.nanoTime() - t0) / 1000.0) / 50_000.0;
```

**Check it:** Confirm `avgMicros` stays well below `500.0 us/op` (`0.5 ms`, leaving over 97% of a 20 ms SystemCore loop free).
{% endstep %}
{% endstepper %}

## If it did not work

- **`findPath(...)` returns `Optional.empty()`:** Your start or goal pose lies inside an inflated obstacle cell. Increase field margin or check `inflationMeters` on `addStaticRect(...)`.
- **Timing test fluctuates on a loaded CI runner:** Warm up the JIT for at least 5,000 iterations before starting `System.nanoTime()`.
