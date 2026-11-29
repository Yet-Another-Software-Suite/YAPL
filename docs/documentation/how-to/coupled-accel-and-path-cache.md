# How do I limit coupled swerve acceleration, cache paths, and auto-generate corner handoffs?

Use this guide to protect a 2027 swerve drivetrain from wheel slip and tip-over, avoid repeating identical pathfinder searches, and compute safe corner speeds around intermediate waypoints.

## Before you start

This guide assumes you already have `yapl-core` installed and a working `YaplMotionController` (see [Install YAPL](../tutorials/install-yapl.md) and [Your First Auto Path](../tutorials/first-auto-path/README.md)).

## Add all three motion upgrades

{% stepper %}
{% step %}
### Limit chassis acceleration across motor, tilt, and carpet grip

`CoupledSwerveAccelLimiter` caps desired `ChassisVelocities` every 20 ms loop using three physical limits: motor back-EMF forward taper (`a_max * (1 - v / v_max)`), center-of-gravity (CG) tilt-over acceleration (`g * min(L, W) / (2 * h) * safetyFactor`), and circular carpet friction skid (`mu * g`). It also includes an X-lock defense planting gate that zeros chassis motion under heavy defense.

```java
// Fragment: fields in your drive subsystem (package first.robot.subsystems)
import org.wpilib.math.kinematics.ChassisVelocities;
import yapl.core.control.CoupledSwerveAccelLimiter;

private final CoupledSwerveAccelLimiter accelLimiter =
    new CoupledSwerveAccelLimiter(CoupledSwerveAccelLimiter.Config.defaultSwerve());

public ChassisVelocities limitChassisCommand(
    ChassisVelocities desired, boolean defensePlantActive, double dtSeconds) {
  accelLimiter.setXLockDefenseActive(defensePlantActive);
  return accelLimiter.limit(desired, dtSeconds);
}
```

**Check it:** Command a step from `0` to `4.8 m/s` in simulation with `dtSeconds = 0.02`. Confirm `vx` ramps at or below `accelLimiter.maxTiltAccelMps2() * 0.02`, and drops immediately to `(0, 0, 0)` when `defensePlantActive` is `true`.
{% endstep %}

{% step %}
### Cache repeated pathfinder queries with obstacle-epoch invalidation

`BoundedPathCache` stores up to `120` recent start-to-goal paths (default `0.8 m` endpoint tolerance) in an LRU map and automatically clears stale paths whenever your dynamic obstacle map epoch increments.

```java
// Fragment: wrap BitSetThetaStarPathfinder with BoundedPathCache
import java.util.List;
import java.util.Optional;
import org.wpilib.math.geometry.Translation2d;
import yapl.core.nav.BitSetThetaStarPathfinder;
import yapl.core.nav.BoundedPathCache;

private final BoundedPathCache pathCache = new BoundedPathCache(120, 0.8);

public List<Translation2d> findPathCached(
    BitSetThetaStarPathfinder pathfinder,
    Translation2d start,
    Translation2d goal,
    long obstacleEpoch) {
  Optional<List<Translation2d>> cached = pathCache.lookup(start, goal, obstacleEpoch);
  if (cached.isPresent()) {
    return cached.get();
  }
  List<Translation2d> fresh = pathfinder.findPath(start, goal).orElse(List.of(start, goal));
  pathCache.put(start, goal, fresh, obstacleEpoch);
  return fresh;
}
```

**Check it:** Query twice with endpoints within `0.8 m` on the same `obstacleEpoch`, then increment `obstacleEpoch` by `1`. Confirm the second call is a cache hit and the incremented epoch clears stale entries automatically.
{% endstep %}

{% step %}
### Generate automatic corner handoff radii and velocity caps

`AutoHandoffGenerator.generate(...)` inspects each interior waypoint turn angle and adjacent segment length, returning a `WaypointProfile` with a safe handoff radius (minimum `0.05 m`) and a lateral-acceleration-bounded corner speed.

```java
// Fragment: pre-process waypoints before passing to PolylineFollower
import java.util.List;
import org.wpilib.math.geometry.Translation2d;
import yapl.core.control.AutoHandoffGenerator;
import yapl.core.control.AutoHandoffGenerator.WaypointProfile;

List<Translation2d> waypoints =
    List.of(
        new Translation2d(0.0, 0.0),
        new Translation2d(2.0, 0.0),
        new Translation2d(2.0, 2.0));

List<WaypointProfile> profiles = AutoHandoffGenerator.generate(waypoints, 4.5, 6.0, 0.9);
```

**Check it:** Inspect `profiles.get(1)` on the 90-degree turn above. Confirm `handoffRadiusMeters() >= 0.05` and `maxCornerSpeedMps() < 4.5 * 0.9`.
{% endstep %}
{% endstepper %}

## If it did not work

- **Robot feels sluggish off the line:** Check `cgHeightMeters` and `tiltSafetyFactor` in `CoupledSwerveAccelLimiter.Config`. Setting `cgHeightMeters` taller than your real robot lowers `maxTiltAccelMps2()`.
- **Cache returns an old route after an obstacle moves:** Make sure your obstacle updater increments `obstacleEpoch` whenever dynamic opponent circles change on the `NavGrid`.
- **Corner speed is too slow on sweeping turns:** Raise `maxLateralAccelMps2` or `safetyFactor` (up to `1.0`) after verifying carpet grip on SystemCore.
