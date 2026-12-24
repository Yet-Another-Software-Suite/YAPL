# PathSpeedLimits

**Package:** `yapl.core.control`\
**Javadoc:** [`PathSpeedLimits`](https://yet-another-software-suite.github.io/YAPL/javadocs/yapl/core/control/PathSpeedLimits.html)

Speed limits that let the robot brake in time, for the corners of a route and for the end of it. [`PolylineFollower`](polyline-follower.md), [`PolarDriveToPose`](polar-drive-to-pose.md) and [`AutoPath`](../trajectory/auto-path.md) all use them, so you only need this class to build your own follower.

```java
import yapl.core.control.PathSpeedLimits;
```

## Constants

* **`CORNER_TOLERANCE_METERS`** (`0.15`): how far the robot may drift past a corner while it turns onto the next segment.
* **`BRAKING_ACCEL_FRACTION`** (`0.7`): share of the acceleration limit that braking plans count on. The rest is room for the drivetrain reaching a new speed a little late.

## Methods

* **`brakingSpeed(double endSpeedMps, double distanceMeters, double accelMps2)`** (`double`): the fastest speed that can still slow to `endSpeedMps` within `distanceMeters`.
* **`cornerSpeed(Translation2d a, Translation2d corner, Translation2d b, double maxSpeedMps, double accelMps2)`** (`double`): the fastest speed for turning from `a -> corner` onto `corner -> b`. Full speed on a straight line, slower for sharper turns.
* **`cornerSpeedAt(List<Translation2d> points, int index, double maxSpeedMps, double accelMps2)`** (`double`): the fastest speed at `points.get(index)`. It skips repeated points, and it also slows down for a curve drawn as many small bends.
* **`speedLimit(List<Translation2d> points, int nextIndex, Translation2d position, double maxSpeedMps, double accelMps2, double cornerLeadMeters)`** (`double`): the speed limit at `position`, low enough to brake for every corner ahead and to stop at the last point.
