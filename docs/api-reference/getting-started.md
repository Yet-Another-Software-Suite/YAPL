# Getting started

1. Add YAPL to your robot project: [Install YAPL](../documentation/tutorials/install-yapl.md).
2. Create a controller and a command, as shown below. For the same code step by step, with a simulated robot, follow [Your First Auto Path](../documentation/tutorials/first-auto-path/README.md).

## Create a controller

```java
package first.robot;

import org.wpilib.driverstation.Alliance;
import org.wpilib.driverstation.MatchState;
import yapl.core.AllianceFlipper;
import yapl.core.MotionController;
import yapl.core.control.PolarDriveToPose;
import yapl.core.control.PolylineFollower;
import yapl.core.nav.BitSetThetaStarPathfinder;
import yapl.core.nav.NavGrid;
import yapl.core.safety.CbfObstacleFilter;
import yapl.core.telemetry.TelemetryVerbosity;

public final class YaplFactory {
  private static final double FIELD_LENGTH_METERS = 16.541;
  private static final double FIELD_WIDTH_METERS = 8.069;
  private static final double CELL_SIZE_METERS = 0.10;

  // Placeholder: half the diagonal of a 0.80 m square robot, plus 0.05 m of margin.
  private static final double INFLATION_METERS = Math.hypot(0.40, 0.40) + 0.05;

  private YaplFactory() {}

  public static NavGrid createNavGrid() {
    var navGrid = new NavGrid(FIELD_LENGTH_METERS, FIELD_WIDTH_METERS, CELL_SIZE_METERS);
    // Placeholder wall on the Blue half, and its rotated twin on the Red half.
    navGrid.addStaticRect(4.0, 3.0, 5.0, 5.0, INFLATION_METERS);
    navGrid.addStaticRect(11.54, 3.07, 12.54, 5.07, INFLATION_METERS);
    return navGrid;
  }

  public static MotionController createController() {
    var controller =
        new MotionController(
                new BitSetThetaStarPathfinder(createNavGrid()),
                PolylineFollower.defaultSwerve(),
                PolarDriveToPose.defaultSwerve(),
                CbfObstacleFilter.defaultFilter(),
                new AllianceFlipper(
                    FIELD_LENGTH_METERS,
                    FIELD_WIDTH_METERS,
                    AllianceFlipper.FlipMode.ROTATIONAL_180),
                YaplFactory::isRedAlliance)
            .withTelemetry("YAPL", TelemetryVerbosity.HIGH);
    controller.warmup();
    return controller;
  }

  private static boolean isRedAlliance() {
    return MatchState.getAlliance().filter(alliance -> alliance == Alliance.RED).isPresent();
  }
}
```

The field, wall and robot sizes are placeholders. Change them to match yours.

## Create a command

```java
Command toGoal =
    PathingCommands.pathfindToPose(
        controller, yaplDrive, driveMechanism, blueGoal, MotionConstraints.defaultSwerve());
```

* **`controller`**: the [MotionController](java-reference/core/motion-controller.md) from above.
* **`yaplDrive`**: a [DriveInterface](java-reference/core/drive-interface.md) for your drivetrain, with field-relative speeds.
* **`driveMechanism`**: the Commands v3 `Mechanism` (or v2 `Subsystem`) that owns the drivetrain.
* **`blueGoal`**: a `Pose2d` written for the Blue alliance.

Call `controller.updateTelemetry()` once per loop in `robotPeriodic()`.

## Find a class

[Java reference](java-reference/java.md) lists every class.
