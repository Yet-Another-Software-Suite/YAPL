# Import Exported Paths

YAPL can follow paths built in [YAPL Studio](use-yapl-studio.md), created in Java, or exported as JSON from PathPlanner, BLine, or Choreo. One generic call, [`PathImporter.importPath(...)`](../../api-reference/java-reference/trajectory/path-importer.md), detects the JSON layout automatically.

{% hint style="info" %}
**WPILib 2027 Coordinate System Transition:** YAPL currently supports both the legacy 2023-2026 `BLUE_WALL` coordinate system (for 2026 REBUILT testing) and the WPILib 2027 SystemCore `CENTER_RED` standard via `FieldCoordinateSystem`. Once the 2027 FRC game is released, all of YAPL (core library, `NavGrid`, `AllianceFlipper`, `AutoPath`, and YAPL Studio) will switch to `CENTER_RED` exclusively.
{% endhint %}

## Before you start

* Place your exported `.json`, `.path`, or `.traj` file inside `src/main/deploy/yapl/` (or `src/main/deploy/autos/paths/`).
* Make sure you have a configured [`MotionController`](../../api-reference/java-reference/core/motion-controller.md) and [`DriveInterface`](../../api-reference/java-reference/core/drive-interface.md).

{% stepper %}
{% step %}
### Place the JSON file in deploy

Save your exported path file at `src/main/deploy/yapl/my_route.json`.

**Check it:** The file is valid JSON and contains at least two waypoints or trajectory samples.
{% endstep %}

{% step %}
### Load it with `PathImporter`

Call `PathImporter.importPath(file)` to parse the file into a standalone [`AutoPath`](../../api-reference/java-reference/trajectory/auto-path.md). You can also call `PathImporter.fromBLineJson(jsonText, "MyBLineRoute")` when loading BLine-Lib 2027 JSON strings directly.

**Check it:** `path.totalTimeSeconds()` returns a positive duration and `path.waypoints().size()` is at least `2`.
{% endstep %}

{% step %}
### Follow the path with `followAutoPath`

Configure [`AutoPlanConfig`](../../api-reference/java-reference/trajectory/auto-plan-config.md) if your path carries event markers, then schedule [`PathingCommands.followAutoPath(...)`](../../api-reference/java-reference/commands/pathing-commands.md) in Commands v3.

**Check it:** In simulation, your robot drives along the imported route, fires any attached event callbacks, and stops cleanly at the final pose.
{% endstep %}
{% endstepper %}

## Supported JSON structures

`PathImporter` detects each layout automatically:

* **PathPlanner anchor-waypoint JSON:** Top-level `waypoints[]` with nested `anchor: {x, y}` objects and optional `idealStartingState` / `goalEndState` headings.
* **BLine-Lib 2027 JSON:** Top-level `path_elements[]` containing `translation`, `waypoint`, `rotation`, and `event_trigger` entries plus optional `constraints.max_velocity_meters_per_sec`.
* **Choreo sampled trajectory JSON:** Top-level `trajectory.samples[]` or `samples[]` with timestamped poses (`t`, `x`, `y`, `heading`) and optional velocities (`vx`, `vy`, `omega`).
* **Native YAPL Studio JSON:** Top-level `waypoints[]` (`x`, `y`, `headingDeg`), optional `events[]` (`PROGRESS_RATIO`, `REMAINING_DISTANCE_METERS`, `ELAPSED_TIME`, `POSE_RADIUS`), and `constraints.maxVelocityMps`.
* **Generic pose or point arrays:** A top-level JSON array (or `poses`, `points`, or `path` field) of `{x, y, headingDeg}` objects or `[x, y]` / `[x, y, headingRad]` tuples.

## The complete file

```java
package first.robot;

import java.io.IOException;
import java.nio.file.Path;
import java.util.List;
import java.util.function.Consumer;
import org.wpilib.command3.Command;
import org.wpilib.command3.Mechanism;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.system.Filesystem;
import yapl.commands3.PathingCommands;
import yapl.core.DriveInterface;
import yapl.core.MotionConstraints;
import yapl.core.MotionController;
import yapl.core.trajectory.AutoPath;
import yapl.core.trajectory.AutoPlanConfig;
import yapl.core.trajectory.PathImporter;

public final class AutoRoutes {
  private AutoRoutes() {}

  public static Command runImportedRoute(
      MotionController controller,
      DriveInterface drive,
      Mechanism driveMechanism,
      MotionConstraints constraints,
      Consumer<String> onEvent)
      throws IOException {
    Path file = Filesystem.getDeployDirectory().toPath().resolve("yapl/my_route.json");
    AutoPath path = PathImporter.importPath(file);
    AutoPlanConfig plan =
        AutoPlanConfig.builder()
            .withConstraints(constraints)
            .withOnEvent(onEvent)
            .withStopAtEnd(true)
            .build();
    return PathingCommands.followAutoPath(controller, drive, driveMechanism, path, plan);
  }

  public static AutoPath buildQuickJavaPath() {
    return PathImporter.fromWaypoints(
        "MidfieldSprint",
        List.of(
            new Pose2d(2.0, 4.0, new Rotation2d()),
            new Pose2d(6.5, 4.0, Rotation2d.fromDegrees(90.0))),
        4.2);
  }
}
```

## Troubleshooting

* **`IllegalArgumentException: Could not detect waypoints or trajectory samples`:** Check that your JSON file uses one of the five layouts above and contains at least two poses.
* **Robot drives backwards on Red alliance:** Verify that your `AllianceFlipper` matches the season's field symmetry (`ROTATIONAL_180` vs `MIRRORED_X`). See [WPILib 2027 Coordinate System](../understanding/coordinate-systems-2027.md).
