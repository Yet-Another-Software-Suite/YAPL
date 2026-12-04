# PathEvent

**Package:** `yapl.core.events`\
**Javadoc:** [`PathEvent`](https://javadocs.yassrobotics.com/yapl/yapl/core/events/PathEvent.html)

Immutable trigger definition attached to an [AutoPath](../trajectory/auto-path.md) and evaluated by [EventTracker](event-tracker.md).

```java
import yapl.core.events.PathEvent;
import yapl.core.events.PathEvent.TriggerType;
```

## Factory methods

| Method | Returns | Description |
| --- | --- | --- |
| `atProgress(double tRatio, String eventName)` | `PathEvent` | Fires when normalized progress reaches `tRatio` in `[0.0, 1.0]` |
| `atRemainingDistance(double metersFromGoal, String eventName)` | `PathEvent` | Fires when remaining distance drops to `<= metersFromGoal` |
| `atTime(double elapsedSeconds, String eventName)` | `PathEvent` | Fires when elapsed path time reaches `>= elapsedSeconds` |
| `atPose(Pose2d triggerPose, double radiusMeters, String eventName)` | `PathEvent` | Fires when robot enters `radiusMeters` of `triggerPose` |

## Evaluation

| Method | Returns | Description |
| --- | --- | --- |
| `isTriggered(double progressRatio, double remainingDistanceMeters, double elapsedSeconds, Pose2d pose)` | `boolean` | Evaluates whether this event's trigger condition is met |
