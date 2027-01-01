# TouchGoalSubscriber

**Package:** `yapl.core.telemetry`\
**Implements:** `AutoCloseable`\
**Javadoc:** [`TouchGoalSubscriber`](https://yet-another-software-suite.github.io/YAPL/javadocs/yapl/core/telemetry/TouchGoalSubscriber.html)

Subscribes to Driver Station Tap-to-Go targets under `/YAPL/TouchGoal/*` over NetworkTables 4 (NT4) and triggers [MotionController.startPathfindToFieldPose](../core/motion-controller.md) (or a custom command scheduling hook) only when `seqNum` strictly increases and the target pose lies within field bounds.

```java
import yapl.core.telemetry.TouchGoalSubscriber;
```

## Subscribed NT4 keys

Under `/YAPL/TouchGoal/`:

* **`x`**, **`y`** (`double`): physical target coordinates in meters in the configured [FieldCoordinateSystem](../core/field-coordinate-system.md) (default `CENTER_RED`).
* **`headingDeg`** (`double`): target heading in degrees.
* **`seqNum`** (`int`): monotonic counter bumped by the Driver Station UI on each Send press.
* **`cancelSeq`** (`int`): monotonic counter bumped by the Driver Station UI on each Cancel press.

Feedback keys published by `TouchGoalSubscriber`:

* **`ackSeq`** (`int`): last accepted (or boot-synced) `seqNum`.
* **`ackCancelSeq`** (`int`): last processed (or boot-synced) `cancelSeq`.
* **`status`** (`string`): last `PollStatus` (`IDLE`, `GOAL_ACCEPTED`, `REJECTED_OUT_OF_BOUNDS`, `REJECTED_NON_FINITE`, `CANCELED`).
* **`coordinateSystem`** (`string`): active `FieldCoordinateSystem` name (`CENTER_RED` or `BLUE_WALL`) so Driver Station UIs can match the robot's frame.

## Constructors and factories

```java
public TouchGoalSubscriber(Consumer<Pose2d> onGoal, Runnable onCancel)
public TouchGoalSubscriber(NavGrid navGrid, Consumer<Pose2d> onGoal, Runnable onCancel)
public TouchGoalSubscriber(
    double fieldLengthMeters,
    double fieldWidthMeters,
    FieldCoordinateSystem coordinateSystem,
    Consumer<Pose2d> onGoal,
    Runnable onCancel)
public TouchGoalSubscriber(
    NetworkTable table,
    double fieldLengthMeters,
    double fieldWidthMeters,
    FieldCoordinateSystem coordinateSystem,
    double boundaryMarginMeters,
    Consumer<Pose2d> onGoal,
    Runnable onCancel)

public static TouchGoalSubscriber forMotionController(
    MotionController controller, DriveInterface drive, MotionConstraints constraints)
public static TouchGoalSubscriber forMotionController(
    MotionController controller, DriveInterface drive, MotionConstraints constraints, NavGrid navGrid)
```

## Methods

* **`poll()`** (`PollStatus`): Call once per robot loop. Cancel always takes priority if `cancelSeq` and `seqNum` both advance on the same loop.
* **`syncToCurrentSequences()`** (`void`): Adopts current NT4 sequence counters and publishes the synced ack baselines without firing callbacks. Called automatically during construction so retained NT4 values never trigger on robot boot; call again in `teleopInit()` to ignore taps received while disabled.
* **`isWithinFieldBounds(double xMeters, double yMeters)`** (`boolean`): Checks whether a point is finite and within the configured field rectangle inset by `boundaryMarginMeters`.
* **`getLastSeqNum()`**, **`getLastCancelSeq()`**, **`getLastAcceptedGoal()`**, **`getLastStatus()`**: Inspect the most recent state.
* **`close()`** (`void`): Closes NT4 subscribers and publishers.
