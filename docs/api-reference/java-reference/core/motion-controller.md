# MotionController

**Package:** `yapl.core`\
**Javadoc:** [`MotionController`](https://yet-another-software-suite.github.io/YAPL/javadocs/yapl/core/MotionController.html)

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
* **`allianceFlipper`**: transforms Blue-alliance goals when `shouldFlipAlliance` returns `true`.
* **`shouldFlipAlliance`**: supplier checked at motion start to decide whether to flip for the Red alliance.

Poses, goals, obstacles, the pathfinder's grid and the flipper must all use the same [FieldCoordinateSystem](field-coordinate-system.md). The default is `CENTER_RED`.

## States (`MotionState`)

* **`IDLE`**: no active motion. `update(...)` returns zero velocities.
* **`FOLLOWING_POLYLINE`**: tracking a pathfinder polyline until entering `terminalHandoffRadiusMeters`.
* **`FOLLOWING_TRAJECTORY`**: following a time-indexed [TrajectorySource](../trajectory/trajectory-source.md). When the time is up, a trajectory that ends at rest hands off to `CLOSE_IN_ALIGN` and lines up on its final pose, so a robot that fell behind still finishes in the right place. One that ends at speed finishes right away. If the robot falls more than half of `terminalHandoffRadiusMeters` behind, the trajectory slows down, and it waits for the robot at the full radius (at least `0.5 m`).
* **`CLOSE_IN_ALIGN`**: final polar alignment to the goal pose.
* **`ARRIVED`**: robot reached goal within position and heading tolerances.
* **`STALLED`**: robot made less than `0.02 m` progress for longer than `stallTimeoutSeconds`. On a trajectory, this only counts while the trajectory waits for the robot.
* **`NO_PATH`**: pathfinder could not find a valid route.

## Telemetry and setup

* **`withTelemetry(String tableName, TelemetryVerbosity verbosity)`** (`MotionController`): Attaches NT4 telemetry and returns `this`.
* **`withTelemetry(String tableName, TelemetryVerbosity verbosity, DataLog dataLog)`** (`MotionController`): Attaches NT4 + WPILib DataLog telemetry.
* **`getTelemetry()`** (`Optional<PathingTelemetry>`): Returns attached telemetry instance, if any.
* **`updateTelemetry()`** (`void`): Publishes the current values. At `HIGH`, it also applies values changed under `Tuning/`. A value you changed stays for the next path too, until you set it back to what the command passes in.
* **`warmup()`** (`void`): Plans one path, so the first real plan is quicker. Call it once at startup.

## Runtime overrides

* **`setRotationOverride(Supplier<OptionalDouble> rotationOverrideRadPerSec)`** (`void`): Replaces the spin YAPL would command. The value is limited to `maxAngularRadPerSec`. It stays set until you clear it.
* **`clearRotationOverride()`** (`void`): Clears any active rotation override.
* **`setDynamicObstacles(List<CircularObstacle> obstacles)`** (`void`): Updates circular obstacles for the CBF filter.

## Motion lifecycle

* **`startPathfindToPose(Pose2d currentPose, ChassisVelocities currentFieldSpeeds, Pose2d blueAllianceGoal, MotionConstraints constraints)`** (`MotionState`): Plans a path once and starts following it. It does not plan again if the map changes.
* **`startPathfindToFieldPose(Pose2d currentPose, ChassisVelocities currentFieldSpeeds, Pose2d fieldGoal, MotionConstraints constraints)`** (`MotionState`): Plans a path to an exact physical field-frame pose without alliance flipping (used by Driver Station Tap-to-Go).
* **`startDriveToPose(Pose2d currentPose, Pose2d blueAllianceGoal, MotionConstraints constraints)`** (`MotionState`): Drives straight to the goal, without planning around walls.
* **`startFollowTrajectory(Pose2d currentPose, TrajectorySource trajectory, MotionConstraints constraints)`** (`MotionState`): Starts following a trajectory by time.
* **`update(Pose2d currentPose, double dtSeconds)`** (`ChassisVelocities`): Advances the FSM and returns field-relative speeds.
* **`cancel()`** (`void`): Stops motion and resets state to `IDLE`.

## State queries

* **`getState()`** (`MotionState`): Current finite-state machine state.
* **`isFinished()`** (`boolean`): `true` in `ARRIVED`, `STALLED`, `NO_PATH`, or `IDLE`.
* **`getActiveGoal()`** (`Pose2d`): Current goal pose (already alliance-flipped).
* **`getActiveConstraints()`** (`MotionConstraints`): Active constraints, including live-tuned values.
* **`getLastCrossTrackErrorMeters()`** (`double`): Distance from the planned line in meters. Never negative.

## Example

```java
// Once, at startup:
controller.withTelemetry("YAPL", TelemetryVerbosity.HIGH);
controller.warmup();

// In robotPeriodic():
controller.updateTelemetry();
```
