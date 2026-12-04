# Getting started

Install YAPL using one of the two mutually exclusive vendordep JSON URLs below. Both pull `yapl-core` automatically.

## Vendordep URLs

* **Commands v3 (recommended for WPILib 2027 SystemCore):** `https://cdn.yassrobotics.com/yapl_commands3.json`
* **Commands v2 (legacy `SubsystemBase` projects):** `https://cdn.yassrobotics.com/yapl_commands2.json`

Do not install both JSON files in the same robot project. Each vendordep declares `conflictsWith` against the other so Gradle catches accidental mixing at build time.

## Install in VS Code

1. Open the WPILib Command Palette (`Ctrl+Shift+P`).
2. Run **WPILib: Manage Vendor Libraries** -> **Install new libraries (online)**.
3. Paste the URL matching your command framework and press Enter.
4. Run `./gradlew compileJava` to confirm Gradle resolves `yapl-core` and your command module.

## Minimal setup (Commands v3)

```java
package first.robot;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import java.nio.file.Path;
import org.wpilib.command3.Command;
import org.wpilib.command3.Mechanism;
import org.wpilib.driverstation.DriverStation;
import yapl.commands3.PathingCommands;
import yapl.core.AllianceFlipper;
import yapl.core.DriveInterface;
import yapl.core.MotionConstraints;
import yapl.core.MotionController;
import yapl.core.control.PolarDriveToPose;
import yapl.core.control.PolylineFollower;
import yapl.core.nav.BitSetThetaStarPathfinder;
import yapl.core.nav.NavGrid;
import yapl.core.nav.NavGridJsonLoader;
import yapl.core.safety.CbfObstacleFilter;
import yapl.core.telemetry.TelemetryVerbosity;

public class PathingSetup {
  private final MotionController controller;

  public PathingSetup(Path navGridPath) throws Exception {
    NavGrid grid = NavGridJsonLoader.fromPath(navGridPath);
    controller =
        new MotionController(
                new BitSetThetaStarPathfinder(grid),
                PolylineFollower.defaultSwerve(),
                PolarDriveToPose.defaultSwerve(),
                CbfObstacleFilter.defaultFilter(),
                new AllianceFlipper(16.54, 8.21, AllianceFlipper.FlipMode.ROTATIONAL_180),
                () ->
                    DriverStation.getAlliance()
                        .map(a -> a == DriverStation.Alliance.Red)
                        .orElse(false))
            .withTelemetry("YAPL", TelemetryVerbosity.MID);
    controller.warmup();
  }

  public Command goToGoal(DriveInterface drive, Mechanism driveMechanism) {
    Pose2d goal = new Pose2d(6.0, 4.0, Rotation2d.fromDegrees(180));
    return PathingCommands.pathfindToPose(
        controller, drive, driveMechanism, goal, MotionConstraints.defaultSwerve());
  }
}
```

Call `controller.updateTelemetry()` once per loop in `robotPeriodic()` so NetworkTables and DataLog stay current.

## Next steps

* Browse the [Java reference overview](java-reference/java.md) for every public class and method.
* Open the [Javadoc](https://javadocs.yassrobotics.com/yapl/) for full parameter and exception details.
