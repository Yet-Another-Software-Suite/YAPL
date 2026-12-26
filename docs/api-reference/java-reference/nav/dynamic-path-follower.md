# DynamicPathFollower

**Package:** `yapl.core.nav`\
**Javadoc:** [`DynamicPathFollower`](https://yet-another-software-suite.github.io/YAPL/javadocs/yapl/core/nav/DynamicPathFollower.html)

Self-contained dynamic navigation controller for moving targets and live robot traffic. Combines [BitSetThetaStarPathfinder](bitset-theta-star-pathfinder.md), bypass-side commitment, stuck-escape recovery, and [AttcCbfSafetyFilter](../safety/attc-cbf-safety-filter.md).

```java
import yapl.core.nav.DynamicPathFollower;
```

Three things to know:

* It never turns the robot. `omega` is always 0, so add your own heading control.
* It clears the dynamic layer of its `NavGrid` each time it plans. Anything you stamped there yourself is lost.
* It expects positions in the same coordinate system as its `NavGrid`.

## Constructors

```java
public DynamicPathFollower(NavGrid navGrid)

public DynamicPathFollower(
    NavGrid navGrid,
    DynamicAvoidanceConfig avoidanceConfig,
    DynamicPathFollowerConfig followerConfig)
```

## Control and telemetry

* **`computeVelocity(Translation2d egoPos, Translation2d goalPos, List<Translation2d> otherRobots, double nowSec, boolean holdAtGoal)`** (`ChassisVelocities`): Computes safe field-relative velocity toward `goalPos`.
* **`withTelemetry(String tableName, TelemetryVerbosity verbosity)`** (`DynamicPathFollower`): Attaches NT4 telemetry and returns `this`.
* **`withTelemetry(String tableName, TelemetryVerbosity verbosity, DataLog dataLog)`** (`DynamicPathFollower`): Attaches NT4 + DataLog telemetry.
* **`getTelemetry()`** (`Optional<PathingTelemetry>`): Returns attached telemetry instance.
* **`updateTelemetry()`** (`void`): Publishes snapshot to NT4 and DataLog.

## Diagnostics and control

* **`getActiveWaypoints()`** (`List<Translation2d>`): Current planned waypoint polyline.
* **`getActiveWaypointIndex()`** (`int`): Index of the waypoint currently targeted.
* **`getTotalReplans()`** (`int`): Total number of replans executed.
* **`getAlternatePathReplans()`** (`int`): Number of replans that switched to an alternate lane.
* **`getAvgReplanMicros()`** (`double`): Average replan time in microseconds.
* **`forceReplan()`** (`void`): Forces a fresh replan on the next `computeVelocity` call.
* **`reset()`** (`void`): Clears active waypoints, timers, and bypass lock.
