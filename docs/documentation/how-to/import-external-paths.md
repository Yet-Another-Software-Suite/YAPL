---
icon: file-import
description: Load a path from PathPlanner, Choreo, BLine or your own JSON and follow it.
---

# How do I import exported paths into YAPL?

[`PathImporter`](../../api-reference/java-reference/trajectory/path-importer.md) reads path files from other tools and works out the format by itself. The result is an [`AutoPath`](../../api-reference/java-reference/trajectory/auto-path.md), which you follow with one command.

You need a working [`MotionController`](../../api-reference/java-reference/core/motion-controller.md) and [`DriveInterface`](../../api-reference/java-reference/core/drive-interface.md). The [first tutorial](../tutorials/first-auto-path/README.md) builds both.

{% stepper %}
{% step %}
### Put the file in your deploy folder

Save the exported file in `src/main/deploy/yapl/`, for example as `my_route.json`.

**Check it:** the file has at least two points.
{% endstep %}

{% step %}
### Load the path

This class loads a path and makes the command that follows it:

```java
package first.robot;

import java.io.IOException;
import java.nio.file.Path;
import org.wpilib.command3.Command;
import org.wpilib.command3.Mechanism;
import org.wpilib.command3.Scheduler;
import org.wpilib.system.Filesystem;
import yapl.commands3.NamedCommands;
import yapl.commands3.PathingCommands;
import yapl.core.AllianceFlipper;
import yapl.core.DriveInterface;
import yapl.core.MotionConstraints;
import yapl.core.MotionController;
import yapl.core.trajectory.AutoPath;
import yapl.core.trajectory.AutoPlanConfig;
import yapl.core.trajectory.PathImporter;

public final class AutoRoutes {
  // Use the same flipper values as your MotionController.
  private static final AllianceFlipper FLIPPER =
      new AllianceFlipper(16.541, 8.069, AllianceFlipper.FlipMode.ROTATIONAL_180);

  private AutoRoutes() {}

  /** Call once at startup. Reading a file takes too long for the robot loop. */
  public static AutoPath loadPath(String fileName) {
    Path file = Filesystem.getDeployDirectory().toPath().resolve("yapl").resolve(fileName);
    try {
      return PathImporter.importPath(file).withAllianceFlipper(FLIPPER);
    } catch (IOException e) {
      throw new IllegalStateException("Could not read " + file, e);
    }
  }

  public static Command followPath(
      MotionController controller, DriveInterface drive, Mechanism driveMechanism, AutoPath path) {
    AutoPlanConfig plan =
        AutoPlanConfig.builder()
            .withConstraints(MotionConstraints.defaultSwerve())
            .withOnEvent(AutoRoutes::runNamedCommand)
            .build();
    return PathingCommands.followAutoPath(controller, drive, driveMechanism, path, plan);
  }

  private static void runNamedCommand(String eventName) {
    NamedCommands.create(eventName).ifPresent(Scheduler.getDefault()::schedule);
  }
}
```

Load the path once, in your `Robot` constructor:

```java
private final AutoPath myRoute = AutoRoutes.loadPath("my_route.json");
```

**Check it:** print `myRoute.totalTimeSeconds()`. It is more than 0.
{% endstep %}

{% step %}
### Follow the path

Start `AutoRoutes.followPath(...)` from an op mode, as in [step 3 of the tutorial](../tutorials/first-auto-path/step-3-commands-and-buttons.md). Run it in simulation first.

**Check it:** the robot follows the route and stops at the end.
{% endstep %}

{% step %}
### Run actions along the way

Register a command under the same name as the event in your file. Do this once at startup:

```java
NamedCommands.register("deployIntake", () -> intake.deploy());
```

`intake.deploy()` stands for your own command.

{% hint style="warning" %}
A command started by an event is canceled when the path command ends. If it must keep going, start it again after the path.
{% endhint %}

**Check it:** the action starts partway along the path in simulation.
{% endstep %}
{% endstepper %}

## What YAPL reads from each file

* **Choreo:** the timed points, with their speeds and event markers. This is the closest match to the original path. For accelerations and splits too, use [`ChoreoTrajectory`](../../api-reference/java-reference/trajectory/choreo-trajectory.md).
* **PathPlanner:** the waypoints, the start and end headings, the top speed and the event markers. **Curves become straight lines** between waypoints. **Event markers run too late** on paths with more than two waypoints ([see the fix](#if-it-does-not-work)).
* **BLine 2027:** the points in `path_elements`, plus rotations, events and the top speed.
* **YAPL Studio:** the waypoints with their top speeds, the events, and the speed and acceleration from the **Robot & Grid** tab.
* **Your own JSON:** a `waypoints` list, or a plain list of poses:

```json
{
  "name": "MyRoute",
  "fieldCoordinateSystem": "CENTER_RED",
  "waypoints": [
    { "x": 6.3, "y": 0.0, "headingDeg": 180 },
    { "x": 1.8, "y": 0.0, "headingDeg": -90 }
  ],
  "constraints": { "maxVelocityMps": 2.0 },
  "events": [
    { "name": "deployIntake", "triggerType": "PROGRESS_RATIO", "value": 0.5 }
  ]
}
```

When a file has only waypoints, YAPL drives straight between them. It speeds up from rest, slows down for corners and stops at the end. It does not go around walls.

## Which origin the file uses

YAPL measures from the center of the field. Files from 2026 tools measure from the Blue corner, so YAPL converts any file that has no `fieldCoordinateSystem` field. It uses the 16.541 m by 8.069 m field for that.

If your tool already exports with the center origin, tell YAPL not to convert:

```java
PathImporter.importPath(file, 3.5, FieldCoordinateSystem.CENTER_RED)
```

The `3.5` is the speed in meters per second for files that don't set one. More in [WPILib 2027 coordinate system](../understanding/coordinate-systems-2027.md).

## If it does not work

* **`Could not detect waypoints or trajectory samples`:** the file is not in one of the formats above, or it has fewer than two points.
* **`Missing numeric field: waypoints[0].x`:** the first waypoint has no X position. It needs an `x` or `xMeters` number.
* **Events work on Blue but not on Red:** distance and position triggers only match Blue poses for now. Use `atProgress` or `atTime`.
* **A PathPlanner event runs too late, or only at the end:** YAPL reads the marker position as a share of the whole path. A marker at `0.9` runs at 90% of the path, not just before the second waypoint. Positions are only roughly right on a two-waypoint path. On longer paths, set the events in Java with [`withEvents`](../../api-reference/java-reference/trajectory/auto-path.md). It replaces every event from the file, so list them all.
* **The whole path is on the other half of the field:** the file uses the center origin but does not say so. See [Which origin the file uses](#which-origin-the-file-uses).
* **`File is marked CENTER_RED but was loaded as BLUE_WALL`:** the file names its own origin. Leave out the last argument.
* **The path is wrong on Red:** check the flip mode. It is `ROTATIONAL_180` for a rotated field and `MIRROR_X` for a mirrored one.
* **The robot stops short of the last point and the state is `STALLED`:** something held it up for longer than `stallTimeoutSeconds`.
* **The path takes longer than planned:** it waits for a robot that falls behind. Lower the top speed so the robot can keep up.
