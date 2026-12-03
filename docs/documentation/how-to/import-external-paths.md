# How do I import exported paths into YAPL?

YAPL is a standalone path generation and path following library. You can author routes directly in
**YAPL Studio** (`studio/index.html`), build them in Java with `YaplPathImporter.fromWaypoints(...)`,
or import exported JSON paths from any external generator using a single generic function:
[`YaplPathImporter.importPath(...)`](../../api-reference/packages/yapl-core-trajectory.md).

## 1. Import any exported JSON file

```java
package first.robot;

import java.nio.file.Path;
import org.wpilib.command3.Command;
import org.wpilib.system.Filesystem;
import yapl.commands3.YaplCommands3;
import yapl.core.YaplMotionController;
import yapl.core.trajectory.YaplPath;
import yapl.core.trajectory.YaplPathImporter;

public final class AutoRoutes {
  public static Command runImportedRoute(YaplMotionController controller) throws Exception {
    Path file = Filesystem.getDeployDirectory().toPath().resolve("yapl/my_route.json");
    YaplPath path = YaplPathImporter.importPath(file);
    return YaplCommands3.followTrajectory(controller, path);
  }
}
```

## 2. Supported generic JSON structures

`YaplPathImporter.importPath(...)` inspects the JSON schema automatically without requiring
source-specific adapters:

* **Native YAPL Studio JSON:** Top-level `waypoints[]` (`x`, `y`, `headingDeg`), optional
  `events[]` (`PROGRESS_RATIO`, `REMAINING_DISTANCE_METERS`, `ELAPSED_TIME`, `POSE_RADIUS`), and
  `constraints.maxVelocityMps`.
* **Sampled trajectory JSON:** Top-level `trajectory.samples[]` or `samples[]` containing
  timestamped poses (`t`, `x`, `y`, `heading`) and optional velocities (`vx`, `vy`, `omega`).
* **Anchor-waypoint JSON:** Top-level `waypoints[]` containing nested `anchor: {x, y}` objects plus
  optional `idealStartingState` and `goalEndState` headings.
* **Generic pose or point arrays:** A top-level JSON array (or `poses` / `points` / `path` array)
  of `{x, y, headingDeg}` objects or `[x, y]` / `[x, y, headingRad]` tuples.

## 3. Build a path directly in Java

```java
YaplPath quickPath =
    YaplPathImporter.fromWaypoints(
        "MidfieldSprint",
        List.of(
            new Pose2d(2.0, 4.0, Rotation2d.kZero),
            new Pose2d(6.5, 4.0, Rotation2d.fromDegrees(90.0))),
        4.2);
```

> **WPILib 2027 Coordinate System Transition:** YAPL currently retains native support for the legacy 2023-2026 `BLUE_WALL` coordinate system for 2026 REBUILT testing alongside `FieldCoordinateSystem.CENTER_RED`. Once the 2027 FRC game is released, all of YAPL (core library, `NavGrid`, `AllianceFlipper`, `YaplPath`, and YAPL Studio) will be updated to use the WPILib 2027 Systemcore `CENTER_RED` coordinate system (origin at field center, `+X` facing away from the Red alliance wall toward Blue) exclusively.
