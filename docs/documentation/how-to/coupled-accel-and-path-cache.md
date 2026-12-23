---
icon: gauge-high
description: Stop wheel slip and tipping, reuse planned paths, and work out safe corner speeds.
---

# How do I limit coupled swerve acceleration, cache paths, and auto-generate corner handoffs?

These are three separate tools. Use only the ones you need:

* [Limit acceleration](#limit-acceleration), if your robot slips or tips when it speeds up.
* [Reuse planned paths](#reuse-planned-paths), if you plan the same route again and again.
* [Work out corner speeds](#work-out-corner-speeds), if you write your own path follower.

## Limit acceleration

[`CoupledSwerveAccelLimiter`](../../api-reference/java-reference/control/coupled-swerve-accel-limiter.md) limits how fast the speed can change. It looks at three things and uses the lowest:

* what the motors can still give at this speed
* how much grip the carpet has
* how hard the robot can accelerate before it tips

<figure><img src="../.gitbook/assets/yapl-coupled-swerve-accel-limits.png" alt="A graph of acceleration against speed. A flat tilt limit and a flat grip limit cross a motor limit that falls as speed rises. The allowed area is under the lowest line."><figcaption><p>The lowest of the three lines wins. The numbers on this graph are an example, not YAPL's defaults.</p></figcaption></figure>

This file also has the corner speeds from further down:

```java
package first.robot;

import java.util.List;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.math.kinematics.ChassisVelocities;
import yapl.core.control.AutoHandoffGenerator;
import yapl.core.control.AutoHandoffGenerator.WaypointProfile;
import yapl.core.control.CoupledSwerveAccelLimiter;

public final class LimitedDrive {
  private static final double LOOP_SECONDS = 0.02;

  // Placeholders: measure these on your own robot.
  private final CoupledSwerveAccelLimiter limiter =
      new CoupledSwerveAccelLimiter(
          new CoupledSwerveAccelLimiter.Config(
              4.8, // top speed, m/s
              12.0, // motor acceleration from a stop, m/s^2
              14.0, // braking, m/s^2
              0.62, // wheelbase, m
              0.62, // trackwidth, m
              0.35, // center of gravity height, m
              0.85, // tilt safety factor
              1.15)); // carpet friction

  private ChassisVelocities desired = new ChassisVelocities();

  /** Give this method to your DriveInterface. It only remembers the request. */
  public void driveFieldRelative(ChassisVelocities velocities) {
    desired = velocities;
  }

  /** Call once per loop, then send the result to your swerve modules. */
  public ChassisVelocities nextVelocities() {
    return limiter.limit(desired, LOOP_SECONDS);
  }

  /** Starts the limiter from the measured speed, such as when the robot is enabled. */
  public void reset(ChassisVelocities measured) {
    limiter.reset(measured.vx, measured.vy, measured.omega);
  }

  public static List<WaypointProfile> cornerProfiles(List<Translation2d> waypoints) {
    // 4.5 m/s cruise, 6.0 m/s^2 sideways, 0.85 safety factor
    return AutoHandoffGenerator.generate(waypoints, 4.5, 6.0, 0.85);
  }
}
```

{% stepper %}
{% step %}
### Put the limiter in your drive class

Give `driveFieldRelative` to your `DriveInterface`. Call `nextVelocities()` in your drive's own periodic code and send the result to the modules.

Run it there every loop, even when no path is running. YAPL sends "stop" only once, and the limiter needs several loops to bring the robot to rest.

**Check it:** in simulation, ask for 4.5 m/s from a stop. With the numbers above, it takes about 1.1 seconds to get there.
{% endstep %}

{% step %}
### Reset it when you enable

Call `reset(...)` with the measured speed each time the robot is enabled.

**Check it:** the robot does not jump when you enable it.
{% endstep %}
{% endstepper %}

`setXLockDefenseActive(true)` makes the limiter return zero speed right away. It does not turn your wheels into an X. Do that in your drive code.

## Reuse planned paths

[`BoundedPathCache`](../../api-reference/java-reference/nav/bounded-path-cache.md) remembers up to 120 paths. Wrap your pathfinder like this, and pass the wrapper to `MotionController`:

```java
package first.robot;

import java.util.List;
import java.util.Optional;
import org.wpilib.math.geometry.Translation2d;
import yapl.core.nav.BoundedPathCache;
import yapl.core.nav.Pathfinder;

/** A Pathfinder that remembers its answers. Pass it to MotionController like any other. */
public final class CachedPathfinder implements Pathfinder {
  private final Pathfinder pathfinder;
  private final BoundedPathCache cache = new BoundedPathCache();
  private long obstacleEpoch = 0;

  public CachedPathfinder(Pathfinder pathfinder) {
    this.pathfinder = pathfinder;
  }

  /** Call this every time you change the NavGrid. Older paths are then ignored. */
  public void obstaclesChanged() {
    obstacleEpoch++;
    cache.setObstacleEpoch(obstacleEpoch);
  }

  @Override
  public Optional<List<Translation2d>> findPath(Translation2d start, Translation2d goal) {
    var cached = cache.lookup(start, goal, obstacleEpoch);
    if (cached.isPresent()) {
      return cached;
    }
    var planned = pathfinder.findPath(start, goal);
    planned.ifPresent(path -> cache.put(start, goal, path, obstacleEpoch));
    return planned;
  }

  @Override
  public void warmup() {
    pathfinder.warmup();
  }
}
```

A saved path counts as a match when its start and goal are both within 0.8 m of the new ones. For a tighter match, use `new BoundedPathCache(120, 0.2)`.

**Check it:** call `findPath` twice with the same points. The second call returns the same path.

{% hint style="warning" %}
Call `obstaclesChanged()` each time you change the [`NavGrid`](../../api-reference/java-reference/nav/nav-grid.md). Otherwise the robot can follow an old path through a new obstacle.
{% endhint %}

## Work out corner speeds

[`AutoHandoffGenerator`](../../api-reference/java-reference/control/auto-handoff-generator.md) gives each waypoint a corner speed. It also gives a **handoff radius**: how close to get before turning toward the next point. `cornerProfiles(...)` in `LimitedDrive` above shows the call.

`MotionController` does not use these numbers. They are for your own follower.

**Check it:** a sharp corner gets a lower speed. With 3 m legs, a 15 degree bend allows 3.8 m/s and a 90 degree corner allows 2.0 m/s.

## If it does not work

* **The robot feels slow in autonomous:** check the center of gravity height and the friction. A height that is too large gives a low tilt limit.
* **The robot jerks when a path starts:** call `reset(...)` with the measured speed first.
* **The robot follows an old path into a parked robot:** `obstaclesChanged()` was not called.
