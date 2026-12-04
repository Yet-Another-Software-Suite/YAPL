---
icon: gauge-high
description: >-
  Prevent wheel slip and robot tip-over with CoupledSwerveAccelLimiter, cache Theta* paths
  with BoundedPathCache, and auto-size corner handoff radii with AutoHandoffGenerator.
---

# How do I limit coupled swerve acceleration, cache paths, and auto-generate corner handoffs?

High-power 2027 swerve drives can easily command more acceleration than carpet traction or a tall elevator's center of gravity can support. YAPL bundles three utilities to keep fast autos smooth, traction-safe, and under budget on **SystemCore**.

## Key Terms on This Page

* **[`CoupledSwerveAccelLimiter`](../../api-reference/java-reference/control/README.md):** Caps commanded `ChassisVelocities` against three physical ceilings at once: **motor back-EMF torque taper** (motors lose torque at high speed), **carpet skid traction** (`mu * g`), and **CG (Center of Gravity) tilt-over**, plus angular acceleration limiting and an **X-lock defense gate**.
* **[`BoundedPathCache`](../../api-reference/java-reference/nav/README.md):** A 120-entry **LRU** (Least Recently Used) cache for [`BitSetThetaStarPathfinder`](../../api-reference/java-reference/nav/README.md) queries that automatically invalidates whenever you bump `setObstacleEpoch(...)`.
* **[`AutoHandoffGenerator`](../../api-reference/java-reference/control/README.md):** Computes safe corner handoff radii (minimum `0.05 m`) and corner speed caps automatically from polyline turn angles and lateral acceleration limits.

<figure><img src="../.gitbook/assets/yapl-coupled-swerve-accel-limits.png" alt="Graph of CoupledSwerveAccelLimiter effective acceleration ceiling combining motor back-EMF torque taper, carpet skid limit, and center-of-gravity tilt-over cap"><figcaption><p>CoupledSwerveAccelLimiter enforces the lowest of three physical limits at every speed so your robot accelerates hard off the line without tipping or skidding.</p></figcaption></figure>

{% stepper %}
{% step %}
### Limit swerve acceleration with `CoupledSwerveAccelLimiter`

Create one limiter from [`CoupledSwerveAccelLimiter.Config.defaultSwerve()`](../../api-reference/java-reference/control/README.md) (or your measured robot parameters) and filter desired velocities every 20 ms:

```java
import org.wpilib.math.kinematics.ChassisVelocities;
import yapl.core.control.CoupledSwerveAccelLimiter;

CoupledSwerveAccelLimiter limiter =
    new CoupledSwerveAccelLimiter(CoupledSwerveAccelLimiter.Config.defaultSwerve());

// Call inside your 20 ms drive loop:
ChassisVelocities tractionSafe = limiter.limit(desiredSpeeds, 0.02);
```

When defending or bracing for a hit, call `limiter.setXLockDefenseActive(true)` to engage the X-lock defense gate cleanly.

**Check it:** Command an instant `0 -> 4.5 m/s` step in simulation and plot speed in AdvantageScope. Confirm the slope stays capped by `limiter.maxTiltAccelMps2()` and tapers smoothly as speed approaches free speed.
{% endstep %}

{% step %}
### Cache repeated pathfinder lookups with `BoundedPathCache`

Wrap [`BitSetThetaStarPathfinder`](../../api-reference/java-reference/nav/README.md) queries with [`BoundedPathCache`](../../api-reference/java-reference/nav/README.md) and bump `setObstacleEpoch(...)` whenever a disabled robot is promoted or demoted in [`NavGrid`](../../api-reference/java-reference/nav/README.md):

```java
import yapl.core.nav.BoundedPathCache;

BoundedPathCache pathCache = new BoundedPathCache();
var cached = pathCache.lookup(startPos, goalPos);
if (cached.isEmpty()) {
  var planned = pathfinder.findPath(startPos, goalPos);
  planned.ifPresent(waypoints -> pathCache.put(startPos, goalPos, waypoints));
}
```

**Check it:** Query the same `(start, goal)` twice and confirm the second call hits the cache in microseconds, then increment `pathCache.setObstacleEpoch(epoch + 1)` and confirm stale paths are ignored.
{% endstep %}

{% step %}
### Auto-generate corner handoff profiles with `AutoHandoffGenerator`

Feed your waypoint list into [`AutoHandoffGenerator.generate(...)`](../../api-reference/java-reference/control/README.md) to compute per-waypoint handoff radii and safe corner speeds automatically instead of hand-tuning every turn.

**Check it:** Confirm sharp 90-degree corners receive lower speed caps than gentle 15-degree bends, and every radius stays [`>= AutoHandoffGenerator.MIN_AUTO_RADIUS_METERS`](../../api-reference/java-reference/control/README.md) (`0.05 m`).
{% endstep %}
{% endstepper %}

## Troubleshooting

| Symptom | Likely Cause | Fix |
| --- | --- | --- |
| Robot feels sluggish right after enabling | Forgot to call `limiter.reset(vx, vy, omega)` when switching from manual to auto | Seed `limiter.reset(...)` with measured chassis speeds on mode transitions. |
| Cached path drives into a newly stalled robot | `setObstacleEpoch(...)` was not incremented after updating [`NavGrid`](../../api-reference/java-reference/nav/README.md) | Increment the obstacle epoch every time [`DisabledRobotObstaclePromoter.stampIntoNavGrid(...)`](../../api-reference/java-reference/nav/README.md) changes blocked cells. |

> **WPILib 2027 Coordinate System Transition:** YAPL currently retains native support for the legacy 2023-2026 `BLUE_WALL` coordinate system for 2026 REBUILT testing alongside `FieldCoordinateSystem.CENTER_RED`. Once the 2027 FRC game is released, all of YAPL (core library, `NavGrid`, `AllianceFlipper`, `AutoPath`, and YAPL Studio) will be updated to use the WPILib 2027 Systemcore `CENTER_RED` coordinate system (origin at field center, `+X` facing away from the Red alliance wall toward Blue) exclusively.
