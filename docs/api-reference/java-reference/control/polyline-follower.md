# PolylineFollower

**Package:** `yapl.core.control`\
**Javadoc:** [`PolylineFollower`](https://yet-another-software-suite.github.io/YAPL/javadocs/yapl/core/control/PolylineFollower.html)

Geometric polyline follower with proportional cross-track correction, projection-based `t_ratio` waypoint handoff, and acceleration-limited velocity output. It slows down before each corner and before the end of the route, so the robot does not swing wide (see [`PathSpeedLimits`](path-speed-limits.md)).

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

* **`setPath(List<Translation2d> waypoints, Rotation2d goalHeading, ChassisVelocities initialSpeeds)`** (`void`): Loads a new polyline (>= 2 points) and seeds velocity continuity.
* **`calculate(Pose2d currentPose, MotionConstraints constraints, double dtSeconds, Supplier<OptionalDouble> rotationOverrideRadPerSec)`** (`ChassisVelocities`): Computes next field-relative velocity command.
* **`getRemainingDistanceMeters(Translation2d currentPos)`** (`double`): Remaining distance along the polyline to the final point.
* **`getLastCrossTrackErrorMeters()`** (`double`): Distance from the path at the most recent `calculate` call. Never negative.
* **`getLastCommandedVelocities()`** (`ChassisVelocities`): Last commanded velocities.
* **`getWaypoints()`** (`List<Translation2d>`): Immutable copy of the active polyline.
