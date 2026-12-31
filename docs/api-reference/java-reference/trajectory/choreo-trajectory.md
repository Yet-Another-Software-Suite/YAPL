# ChoreoTrajectory

**Package:** `yapl.core.trajectory`\
**Javadoc:** [`ChoreoTrajectory`](https://yet-another-software-suite.github.io/YAPL/javadocs/yapl/core/trajectory/ChoreoTrajectory.html)

A swerve trajectory from a Choreo `.traj` file, as a WPILib `HolonomicTrajectory`. You don't need ChoreoLib.

```java
import yapl.core.trajectory.ChoreoTrajectory;
```

It reads schema version 3, which Choreo 2026 and Choreo `v2027.0.0-alpha-3` write. The version is near the top of the file. Every other version is refused.

## Coordinate system

The result is always `CENTER_RED`, the same frame as WPILib's `Field.OriginPosition.FIELD_CENTER`. Choreo measures from the Blue corner, so poses, velocities and accelerations are converted for a `16.541` by `8.069` meter field.

If your file already uses the center origin, pass `FieldCoordinateSystem.CENTER_RED` or add a top-level `fieldCoordinateSystem` field. More in [WPILib 2027 coordinate system](../../../documentation/understanding/coordinate-systems-2027.md).

## Read a file

* **`load(Path trajFile)`** (`ChoreoTrajectory`): Reads a file. Call it once at startup.
* **`load(Path trajFile, FieldCoordinateSystem fileSystem)`** (`ChoreoTrajectory`): Same, for a file written in `fileSystem`.
* **`parse(String json)`** (`ChoreoTrajectory`): Reads the text of a file.
* **`parse(String json, FieldCoordinateSystem fileSystem)`** (`ChoreoTrajectory`): Same, for text written in `fileSystem`.

## Record components

* **`name`**: trajectory name from the file.
* **`trajectory`**: the `HolonomicTrajectory`. `trajectory().sampleAt(seconds)` returns a pose, velocity and acceleration.
* **`events`**: one [`PathEvent`](../events/path-event.md) for each marker, timed from the start.
* **`waypointTimesSeconds`**: when the robot reaches each waypoint.
* **`splits`**: index of the first sample of each split.
* **`skippedEvents`**: names of markers that can never run. They have no waypoint, a time before the start, or a blank name.

## Other methods

* **`flip(AllianceFlipper flipper)`** (`ChoreoTrajectory`): Returns the trajectory for the other alliance. Event times stay the same.
* **`toAutoPath(AllianceFlipper flipper)`** (`AutoPath`): Returns an [`AutoPath`](auto-path.md) for YAPL's commands. It has no accelerations.

Both need a flipper for `CENTER_RED` poses, which is the default.

## Example

This follows the trajectory with your own controller and runs its event markers:

```java
ChoreoTrajectory choreo = ChoreoTrajectory.load(file);
EventTracker tracker = new EventTracker(choreo.events());

// In the loop, with the seconds since the start:
HolonomicSample target = choreo.trajectory().sampleAt(seconds);
double progress = seconds / choreo.trajectory().duration();
tracker.update(progress, Double.NaN, seconds, target.pose, name -> runAction(name));
```

`runAction` stands for your own method. Each marker runs once. Call `tracker.reset()` before you run the trajectory again.

## If it does not work

* **`has schema version 4, but YAPL reads version 3`:** a newer Choreo saved the file. Export it from Choreo 2026 or `v2027.0.0-alpha-3`.
* **`has no samples`:** generate the trajectory in Choreo, then save it.
* **`is for a Differential drive`:** only swerve trajectories can be read.
* **An event never runs:** print `skippedEvents()`. If the name is there, attach the marker to a waypoint in Choreo and generate again.
