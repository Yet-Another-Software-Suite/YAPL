# Coupled Accel Limiter, Path Cache & Auto Handoff

Use this guide to protect a 2027 swerve drivetrain from wheel slip and tip-over, avoid repeating identical pathfinder searches, and compute safe corner speeds around intermediate waypoints.

## Before you start

This guide assumes you already have `yapl-core` installed and a basic `YaplMotionController` working (see [Installation & Vendordeps](../getting-started/installation.md) and [Quickstart](../getting-started/quickstart.md)).

## Add the three upgrades

{% stepper %}
{% step %}
### Limit chassis acceleration across motor, tilt, and carpet grip

`CoupledSwerveAccelLimiter` caps desired `ChassisVelocities` each loop using three physical bounds: motor back-EMF forward taper, center-of-gravity (CG) tilt-over acceleration, and circular carpet friction skid. It also includes an X-lock defense gate that zeros chassis motion when defending.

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

**Check it:** Command a sudden step from `0` to `4.8 m/s` in simulation with `dtSeconds = 0.02`. Confirm the output `vx` ramps smoothly at or below `accelLimiter.maxTiltAccelMps2() * 0.02`, and drops immediately to `(0, 0, 0)` when `defensePlantActive` is `true`.
{% endstep %}

{% step %}
### Cache repeated pathfinder queries with obstacle-epoch invalidation

`BoundedPathCache` stores up to `120` recent start-to-goal paths (default `0.8 m` endpoint tolerance) in an LRU map and automatically clears stale paths whenever your dynamic obstacle map epoch increments.

```java
// Fragment: wrap your BitSetThetaStarPathfinder lookup
import java.util.List;
import java.util.Optional;
import org.wpilib.math.geometry.Translation2d;
import yapl.core.nav.BoundedPathCache;

private final BoundedPathCache pathCache = new BoundedPathCache(120, 0.8);

public List<Translation2d> findPathCached(
    Translation2d start, Translation2d goal, long obstacleEpoch) {
  Optional<List<Translation2d>> cached = pathCache.lookup(start, goal, obstacleEpoch);
  if (cached.isPresent()) {
    return cached.get();
  }
  List<Translation2d> fresh = List.of(start, goal); // Replace with your pathfinder call
  pathCache.put(start, goal, fresh, obstacleEpoch);
  return fresh;
}
```

**Check it:** Call `findPathCached` twice with endpoints within `0.8 m` and the same `obstacleEpoch`, then bump `obstacleEpoch` by `1`. Confirm the second call returns a cache hit and the bumped epoch clears `pathCache.size()` back to `0` before storing the new path.
{% endstep %}

{% step %}
### Generate automatic corner handoff radii and velocity caps

`AutoHandoffGenerator.generate(...)` inspects each interior waypoint angle and segment length, returning a `WaypointProfile` with a safe handoff radius (minimum `0.05 m`) and a lateral-acceleration-bounded corner speed.

```java
// Fragment: pre-process a waypoint list before running PolylineFollower
import java.util.List;
import org.wpilib.math.geometry.Translation2d;
import yapl.core.control.AutoHandoffGenerator;
import yapl.core.control.AutoHandoffGenerator.WaypointProfile;

List<Translation2d> waypoints =
    List.of(
        new Translation2d(0.0, 0.0),
        new Translation2d(2.0, 0.0),
        new Translation2d(2.0, 2.0));

List<WaypointProfile> profiles =
    AutoHandoffGenerator.generate(waypoints, 4.5, 6.0, 0.9);
```

**Check it:** Inspect `profiles.get(1)` for the 90-degree corner above. Confirm `handoffRadiusMeters()` is at least `0.05` and `maxCornerSpeedMps()` is strictly lower than the straight-line speed `4.5 * 0.9`.
{% endstep %}
{% endstepper %}

## If it did not work

- **Robot feels sluggish off the line:** Check `cgHeightMeters` and `tiltSafetyFactor` in `CoupledSwerveAccelLimiter.Config`. A placeholder `cgHeightMeters` that is too tall lowers `maxTiltAccelMps2()` below your real robot limit.
- **Path cache returns an old route after an obstacle moves:** Make sure your obstacle tracker increments `obstacleEpoch` whenever a robot or field obstacle updates on the grid.
- **Corner speed is too conservative on gentle bends:** Increase `maxLateralAccelMps2` or `safetyFactor` (up to `1.0`) in `AutoHandoffGenerator.generate(...)` after testing carpet grip on SystemCore.
