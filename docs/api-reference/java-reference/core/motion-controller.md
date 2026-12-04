# MotionController

**Package:** `yapl.core`\
**Javadoc:** [`MotionController`](https://javadocs.yassrobotics.com/yapl/yapl/core/MotionController.html)

Orchestrates autonomous and teleop-assisted motion through an explicit finite-state machine (`MotionState`). It pairs a [Pathfinder](../nav/pathfinder.md), [PolylineFollower](../control/polyline-follower.md), [PolarDriveToPose](../control/polar-drive-to-pose.md), [CbfObstacleFilter](../safety/cbf-obstacle-filter.md), and [AllianceFlipper](alliance-flipper.md) into one controller.

```java
import yapl.core.MotionController;
import yapl.core.MotionController.MotionState;
```

## Constructor

```java
public MotionController(
    Pathfinder pathfinder,
    PolylineFollower polylineFollower,
    PolarDriveToPose closeInAligner,
    CbfObstacleFilter cbfFilter,
    AllianceFlipper allianceFlipper,
    BooleanSupplier shouldFlipAlliance)
```

* **`pathfinder`**: grid or graph pathfinder used by `startPathfindToPose`.
* **`polylineFollower`**: geometric follower used while traversing a planned polyline.
* **`closeInAligner`**: polar aligner used during `CLOSE_IN_ALIGN` and `startDriveToPose`.
* **`cbfFilter`**: safety filter applied to every output velocity when dynamic obstacles are set.
* **`allianceFlipper`**: transforms blue-origin goals and trajectories when `shouldFlipAlliance` returns `true`.
* **`shouldFlipAlliance`**: supplier checked at motion start to decide whether to flip for the Red alliance.

## States (`MotionState`)

* **`IDLE`**: no active motion. `update(...)` returns zero velocities.
* **`FOLLOWING_POLYLINE`**: tracking a pathfinder polyline until entering `terminalHandoffRadiusMeters`.
* **`FOLLOWING_TRAJECTORY`**: tracking a time-indexed [TrajectorySource](../trajectory/trajectory-source.md).
* **`CLOSE_IN_ALIGN`**: final polar alignment to the goal pose.
* **`ARRIVED`**: robot reached goal within position and heading tolerances.
* **`STALLED`**: robot made less than `0.02 m` progress for longer than `stallTimeoutSeconds`.
* **`NO_PATH`**: pathfinder could not find a valid route.

## Telemetry and setup

| Method | Returns | Description |
| --- | --- | --- |
| `withTelemetry(String tableName, TelemetryVerbosity verbosity)` | `MotionController` | Attaches NT4 telemetry and returns `this` |
| `withTelemetry(String tableName, TelemetryVerbosity verbosity, DataLog dataLog)` | `MotionController` | Attaches NT4 + WPILib DataLog telemetry |
| `getTelemetry()` | `Optional<PathingTelemetry>` | Returns attached telemetry instance, if any |
| `updateTelemetry()` | `void` | Publishes snapshot and polls `HIGH` live tuning |
| `warmup()` | `void` | Runs pathfinder JIT warmup before autonomous |

## Runtime overrides

| Method | Returns | Description |
| --- | --- | --- |
| `setRotationOverride(Supplier<OptionalDouble> rotationOverrideRadPerSec)` | `void` | Overrides angular velocity while driving |
| `clearRotationOverride()` | `void` | Clears any active rotation override |
| `setDynamicObstacles(List<CircularObstacle> obstacles)` | `void` | Updates circular obstacles for the CBF filter |

## Motion lifecycle

| Method | Returns | Description |
| --- | --- | --- |
| `startPathfindToPose(Pose2d start, ChassisVelocities speeds, Pose2d blueGoal, MotionConstraints constraints)` | `MotionState` | Plans a path and starts polyline tracking |
| `startDriveToPose(Pose2d start, Pose2d blueGoal, MotionConstraints constraints)` | `MotionState` | Starts direct close-in alignment without pathfinding |
| `startFollowTrajectory(TrajectorySource trajectory, Pose2d start, MotionConstraints constraints)` | `MotionState` | Starts time-indexed trajectory tracking |
| `update(Pose2d currentPose, double dtSeconds)` | `ChassisVelocities` | Advances the FSM and returns field-relative speeds |
| `cancel()` | `void` | Stops motion and resets state to `IDLE` |

## State queries

| Method | Returns | Description |
| --- | --- | --- |
| `getState()` | `MotionState` | Current finite-state machine state |
| `isFinished()` | `boolean` | `true` in `ARRIVED`, `STALLED`, `NO_PATH`, or `IDLE` |
| `getActiveGoal()` | `Pose2d` | Current goal pose (already alliance-flipped) |
| `getActiveConstraints()` | `MotionConstraints` | Active constraints, including live-tuned values |
| `getLastCrossTrackErrorMeters()` | `double` | Most recent cross-track error in meters |

## Example

```java
controller.warmup();
controller.withTelemetry("YAPL", TelemetryVerbosity.HIGH);

// In robotPeriodic():
controller.updateTelemetry();
```
