# AutoPath

**Package:** `yapl.core.trajectory`\
**Implements:** [TrajectorySource](trajectory-source.md)\
**Javadoc:** [`AutoPath`](https://yet-another-software-suite.github.io/YAPL/javadocs/yapl/core/trajectory/AutoPath.html)

Immutable autonomous path holding waypoints, time-indexed [TrajectorySample](trajectory-sample.md)s, [PathEvent](../events/path-event.md) triggers, cruise speed, and alliance flipping. If constructed with waypoints only, YAPL makes samples along straight lines between them, at one constant speed.

```java
import yapl.core.trajectory.AutoPath;
```

{% hint style="warning" %}
A path does not go around walls. The robot drives straight from each waypoint to the next, so place enough of them to keep those lines clear.
{% endhint %}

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

* **`name()`** (`String`): Human-readable path name.
* **`waypoints()`** (`List<Pose2d>`): Immutable boundary or control waypoints.
* **`samples()`** (`List<TrajectorySample>`): Immutable dense trajectory samples.
* **`events()`** (`List<PathEvent>`): Immutable list of path-synchronized events.
* **`cruiseSpeedMps()`** (`double`): Default cruise speed in meters per second.
* **`withAllianceFlipper(AllianceFlipper flipper)`** (`AutoPath`): Returns a copy that flips with `flipper` on Red. A path does not use the [MotionController](../core/motion-controller.md) flipper, so pass the same one here. The default is a `16.541` by `8.069` meter field, rotated, with `CENTER_RED` poses. The poses are not converted, so the flipper must use the coordinate system they are already in.
* **`withEvents(List<PathEvent> updatedEvents)`** (`AutoPath`): Returns a copy with replacement `PathEvent` triggers.
* **`totalTimeSeconds()`** (`double`): Total trajectory duration in seconds.
* **`sampleAt(double timestampSeconds, boolean flipForRed)`** (`Optional<TrajectorySample>`): Interpolates pose and velocity at `timestampSeconds`.
