# AutoHandoffGenerator

**Package:** `yapl.core.control`\
**Javadoc:** [`AutoHandoffGenerator`](https://yet-another-software-suite.github.io/YAPL/javadocs/yapl/core/control/AutoHandoffGenerator.html)

Computes safe corner handoff radii and corner speeds automatically from waypoint geometry and maximum lateral acceleration.

```java
import yapl.core.control.AutoHandoffGenerator;
import yapl.core.control.AutoHandoffGenerator.WaypointProfile;
```

## Methods

* **`generate(List<Translation2d> waypoints, double maxLinearSpeedMps, double maxLateralAccelMps2, double safetyFactor)`** (`List<WaypointProfile>`): Works out one profile per waypoint. `safetyFactor` scales the corner speeds down, such as `0.85`.

## WaypointProfile

```java
public record WaypointProfile(
    Translation2d position, double handoffRadiusMeters, double maxCornerSpeedMps)
```

* **`position`**: the waypoint.
* **`handoffRadiusMeters`**: how close to get before turning to the next waypoint. At least `0.05`.
* **`maxCornerSpeedMps`**: the speed limit at this corner. Sharper corners get lower speeds.

[MotionController](../core/motion-controller.md) does not use these profiles. They are for your own path follower.
