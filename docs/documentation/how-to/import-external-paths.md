# Import Exported Paths

YAPL can follow paths built in [YAPL Studio](use-yapl-studio.md), created in Java, or exported as JSON from any external generator. One generic function, [`YaplPathImporter.importPath(...)`](../../api-reference/packages/yapl-core-trajectory.md), detects the JSON layout automatically.

{% hint style="info" %}
**WPILib 2027 Coordinate System Transition:** YAPL currently supports both the legacy 2023-2026 `BLUE_WALL` coordinate system (for 2026 REBUILT testing) and the WPILib 2027 SystemCore `CENTER_RED` standard via `FieldCoordinateSystem`. Once the 2027 FRC game is released, all of YAPL (core library, `NavGrid`, `AllianceFlipper`, `YaplPath`, and YAPL Studio) will switch to `CENTER_RED` exclusively.
{% endhint %}

## Before you start

* Place your exported `.json` file inside `src/main/deploy/yapl/`.
* Make sure you have a configured [`YaplMotionController`](../../api-reference/packages/yapl-core.md) and [`DriveInterface`](../../api-reference/packages/yapl-core.md).

{% stepper %}
{% step %}
### Place the JSON file in deploy

Save your exported path file at `src/main/deploy/yapl/my_route.json`.

**Check it:** The file is valid JSON and contains at least two waypoints or trajectory samples.
{% endstep %}

{% step %}
### Load it with `YaplPathImporter`

Call `YaplPathImporter.importPath(file)` to parse the file into a standalone [`YaplPath`](../../api-reference/packages/yapl-core-trajectory.md). `YaplPath` implements `TrajectorySource` directly, so you can pass it straight into `YaplCommands3.followTrajectory(...)`.

**Check it:** `path.totalTimeSeconds()` returns a positive duration and `path.waypoints().size()` is at least `2`.
{% endstep %}

{% step %}
### Follow the path in Commands v3

Schedule the command returned by `YaplCommands3.followTrajectory(...)` in your autonomous routine.

**Check it:** In simulation, your robot drives along the imported route and stops cleanly at the final pose.
{% endstep %}
{% endstepper %}

## Supported generic JSON structures

`YaplPathImporter` inspects the JSON shape automatically without source-specific adapters:

* **Native YAPL Studio JSON:** Top-level `waypoints[]` (`x`, `y`, `headingDeg`), optional `events[]` (`PROGRESS_RATIO`, `REMAINING_DISTANCE_METERS`, `ELAPSED_TIME`, `POSE_RADIUS`), and `constraints.maxVelocityMps`.
* **Sampled trajectory JSON:** Top-level `trajectory.samples[]` or `samples[]` with timestamped poses (`t`, `x`, `y`, `heading`) and optional velocities (`vx`, `vy`, `omega`).
* **Anchor-waypoint JSON:** Top-level `waypoints[]` with nested `anchor: {x, y}` objects and optional `idealStartingState` / `goalEndState` headings.
* **Generic pose or point arrays:** A top-level JSON array (or `poses`, `points`, or `path` field) of `{x, y, headingDeg}` objects or `[x, y]` / `[x, y, headingRad]` tuples.

## The complete file

```java
package first.robot;

import java.io.IOException;
import java.nio.file.Path;
import java.util.List;
import org.wpilib.command3.Command;
import org.wpilib.command3.Mechanism;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.system.Filesystem;
import yapl.commands3.YaplCommands3;
import yapl.core.DriveInterface;
import yapl.core.MotionConstraints;
import yapl.core.YaplMotionController;
import yapl.core.trajectory.YaplPath;
import yapl.core.trajectory.YaplPathImporter;

public final class AutoRoutes {
  private AutoRoutes() {}

  public static Command runImportedRoute(
      YaplMotionController controller,
      DriveInterface drive,
      Mechanism driveMechanism,
      MotionConstraints constraints)
      throws IOException {
    Path file = Filesystem.getDeployDirectory().toPath().resolve("yapl/my_route.json");
    YaplPath path = YaplPathImporter.importPath(file);
    return YaplCommands3.followTrajectory(controller, drive, driveMechanism, path, constraints);
  }

  public static YaplPath buildQuickJavaPath() {
    return YaplPathImporter.fromWaypoints(
        "MidfieldSprint",
        List.of(
            new Pose2d(2.0, 4.0, new Rotation2d()),
            new Pose2d(6.5, 4.0, Rotation2d.fromDegrees(90.0))),
        4.2);
  }
}
```

## Troubleshooting

* **`IllegalArgumentException: Could not detect waypoints or trajectory samples`:** Check that your JSON file uses one of the four layouts above and has at least two poses.
* **Robot drives backwards on Red alliance:** Verify that your `AllianceFlipper` matches the season's field symmetry (`ROTATIONAL_180` vs `MIRROR_X`). See [WPILib 2027 Coordinate System](../understanding/coordinate-systems-2027.md).
