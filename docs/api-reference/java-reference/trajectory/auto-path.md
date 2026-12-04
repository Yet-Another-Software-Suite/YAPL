# AutoPath

**Package:** `yapl.core.trajectory`\
**Implements:** [TrajectorySource](trajectory-source.md)\
**Javadoc:** [`AutoPath`](https://javadocs.yassrobotics.com/yapl/yapl/core/trajectory/AutoPath.html)

Immutable autonomous path holding waypoints, time-indexed [TrajectorySample](trajectory-sample.md)s, [PathEvent](../events/path-event.md) triggers, cruise speed, and alliance flipping. If constructed with waypoints only, YAPL synthesizes smooth constant-cruise samples automatically.

```java
import yapl.core.trajectory.AutoPath;
```

## Constructor

```java
public AutoPath(
    String name,
    List<Pose2d> waypoints,
    List<TrajectorySample> samples,
    List<PathEvent> events,
    double cruiseSpeedMps,
    AllianceFlipper allianceFlipper)
```

## Methods

| Method | Returns | Description |
| --- | --- | --- |
| `name()` | `String` | Human-readable path name |
| `waypoints()` | `List<Pose2d>` | Immutable boundary or control waypoints |
| `samples()` | `List<TrajectorySample>` | Immutable dense trajectory samples |
| `events()` | `List<PathEvent>` | Immutable list of path-synchronized events |
| `cruiseSpeedMps()` | `double` | Default cruise speed in meters per second |
| `withAllianceFlipper(AllianceFlipper flipper)` | `AutoPath` | Returns a copy using a custom `AllianceFlipper` |
| `withEvents(List<PathEvent> updatedEvents)` | `AutoPath` | Returns a copy with replacement `PathEvent` triggers |
| `totalTimeSeconds()` | `double` | Total trajectory duration in seconds |
| `sampleAt(double timestampSeconds, boolean flipForRed)` | `Optional<TrajectorySample>` | Interpolates pose and velocity at `timestampSeconds` |
