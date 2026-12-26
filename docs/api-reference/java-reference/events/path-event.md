# PathEvent

**Package:** `yapl.core.events`\
**Javadoc:** [`PathEvent`](https://yet-another-software-suite.github.io/YAPL/javadocs/yapl/core/events/PathEvent.html)

Immutable trigger definition attached to an [`AutoPath`](../trajectory/auto-path.md) and evaluated by [EventTracker](event-tracker.md).

```java
import static org.wpilib.units.Units.Meters;
import static org.wpilib.units.Units.Seconds;

import yapl.core.events.PathEvent;
import yapl.core.events.PathEvent.TriggerType;
```

## Factory methods

* **`atProgress(double tRatio, String eventName)`** (`PathEvent`): Fires when normalized path progress reaches `tRatio` in `[0.0, 1.0]`.
* **`atRemainingDistance(Distance distanceFromGoal, String eventName)`** (`PathEvent`): Fires when remaining distance to the goal drops to `distanceFromGoal` or less.
* **`atRemainingDistance(double metersFromGoal, String eventName)`** (`PathEvent`): Raw-meter overload of `atRemainingDistance`.
* **`atTime(Time elapsedTime, String eventName)`** (`PathEvent`): Fires when elapsed path time reaches `elapsedTime` or more.
* **`atTime(double elapsedSeconds, String eventName)`** (`PathEvent`): Raw-second overload of `atTime`.
* **`atPose(Pose2d triggerPose, Distance radius, String eventName)`** (`PathEvent`): Fires when the robot enters `radius` of `triggerPose`.
* **`atPose(Pose2d triggerPose, double radiusMeters, String eventName)`** (`PathEvent`): Raw-meter overload of `atPose`.

{% hint style="warning" %}
In `followAutoPath`, `atRemainingDistance` and `atPose` compare against Blue poses. On Red, use `atProgress` or `atTime`.
{% endhint %}

## Evaluation

* **`isTriggered(double progressRatio, double remainingDistanceMeters, double elapsedSeconds, Pose2d pose)`** (`boolean`): Returns `true` once this event's trigger condition is met on the current loop tick.

## Example

```java
PathEvent spinUp = PathEvent.atRemainingDistance(Meters.of(1.5), "spinUpShooter");
PathEvent deploy = PathEvent.atTime(Seconds.of(0.4), "deployIntake");
```
