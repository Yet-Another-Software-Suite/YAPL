# PolylineFollower

**Package:** `yapl.core.control`\
**Javadoc:** [`PolylineFollower`](https://javadocs.yassrobotics.com/yapl/yapl/core/control/PolylineFollower.html)

Geometric polyline follower with cross-track PID correction, projection-based `t_ratio` waypoint handoff, and acceleration-limited velocity output.

```java
import yapl.core.control.PolylineFollower;
```

## Constructor and factory

```java
public PolylineFollower(
    double translationKp,
    double crossTrackKp,
    double headingKp,
    double handoffRadiusMeters)

public static PolylineFollower defaultSwerve() // (3.0, 2.5, 5.0, 0.35)
```

## Methods

* **`setPath(List<Translation2d> waypoints, Rotation2d goalHeading, ChassisVelocities initialSpeeds)`** - Returns: `void`; Description: Loads a new polyline (>= 2 points) and seeds velocity continuity
* **`calculate(Pose2d currentPose, MotionConstraints constraints, double dtSeconds, Supplier<OptionalDouble> rotationOverrideRadPerSec)`** - Returns: `ChassisVelocities`; Description: Computes next field-relative velocity command
* **`getRemainingDistanceMeters(Translation2d currentPos)`** - Returns: `double`; Description: Remaining distance along the polyline to the final point
* **`getLastCrossTrackErrorMeters()`** - Returns: `double`; Description: Signed cross-track error from the most recent `calculate` call
* **`getLastCommandedVelocities()`** - Returns: `ChassisVelocities`; Description: Last commanded velocities
* **`getWaypoints()`** - Returns: `List<Translation2d>`; Description: Immutable copy of the active polyline
