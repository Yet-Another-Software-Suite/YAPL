---
icon: gamepad
description: >-
  Bind YAPL pathfinding and mechanism triggers to autonomous and driver buttons using
  WPILib 2027 Commands v3 (recommended) or legacy Commands v2.
---

# Step 3: Bind Commands (v3 & v2)

Now connect your [`MotionController`](step-2-controller-and-navgrid.md) and [`DriveInterface`](step-1-drive-interface.md) to real robot commands.

## Key Terms on This Page

* **Commands v3 (`first.robot.Robot`):** WPILib 2027's coroutine command framework. Subsystems and bindings live directly in `first.robot.Robot` (there is no `RobotContainer` class), and cleanup runs inside `.whenCanceled(...)`.
* **Mechanism (Commands v3):** WPILib 2027's requirement handle that ensures only one command controls your swerve drivetrain at a time.
* **[`MotionConstraints`](../../../api-reference/java-reference/core/README.md):** Velocity, acceleration, and arrival tolerance limits passed into each path command.
* **[`NamedCommands`](../../../api-reference/java-reference/commands/pathing-commands.md):** YAPL's unified command registry so you can also fire intake/arm/shooter commands along paths.

{% stepper %}
{% step %}
### Bind an autonomous path and a teleop align button

Choose the tab matching your robot's command framework. Both tabs are complete and self-contained.

{% tabs %}
{% tab title="Commands v3 (WPILib 2027)" %}
```java
package first.robot;

import org.wpilib.command3.Command;
import org.wpilib.command3.Mechanism;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import yapl.commands3.PathingCommands;
import yapl.core.DriveInterface;
import yapl.core.MotionConstraints;
import yapl.core.MotionController;

public final class RobotPaths {
  private static final Pose2d BLUE_SCORE_POSE = new Pose2d(5.2, 4.0, new Rotation2d());
  private static final MotionConstraints SAFE_FIRST_RUN = MotionConstraints.defaultSwerve();

  private RobotPaths() {}

  public static Command firstAutoPath(
      MotionController controller, DriveInterface drive, Mechanism driveMechanism) {
    return PathingCommands.pathfindToPose(
        controller, drive, driveMechanism, BLUE_SCORE_POSE, SAFE_FIRST_RUN);
  }

  public static Command quickAlignToPose(
      MotionController controller,
      DriveInterface drive,
      Mechanism driveMechanism,
      Pose2d targetPose) {
    return PathingCommands.driveToPose(
        controller, drive, driveMechanism, targetPose, SAFE_FIRST_RUN);
  }
}
```
{% endtab %}

{% tab title="Commands v2 (Legacy)" %}
```java
package frc.robot;

import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Subsystem;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import yapl.commands2.PathingCommands;
import yapl.core.DriveInterface;
import yapl.core.MotionConstraints;
import yapl.core.MotionController;

public final class LegacyRobotPaths {
  private static final Pose2d BLUE_SCORE_POSE = new Pose2d(5.2, 4.0, new Rotation2d());
  private static final MotionConstraints SAFE_FIRST_RUN = MotionConstraints.defaultSwerve();

  private LegacyRobotPaths() {}

  public static Command firstAutoPath(
      MotionController controller, DriveInterface drive, Subsystem driveSubsystem) {
    return PathingCommands.pathfindToPose(
        controller, drive, driveSubsystem, BLUE_SCORE_POSE, SAFE_FIRST_RUN);
  }
}
```
{% endtab %}
{% endtabs %}

**Check it:** Trigger `firstAutoPath(...)` in simulation. Confirm that releasing or canceling the command immediately calls `drive.stop()` so the robot never coasts unchecked.
{% endstep %}

{% step %}
### Add safe driver takeover

Bind your teleop align button with `whileTrue(...)` (not `onTrue(...)`) so the driver can let go of the button at any moment to regain full manual joystick control.

**Check it:** Hold the align button in simulation, release it halfway to the goal, and verify the swerve immediately returns to joystick control with zero residual velocity.
{% endstep %}
{% endstepper %}

## Troubleshooting

| Symptom | Likely Cause | Fix |
| --- | --- | --- |
| Robot keeps creeping after canceling a path | Cleanup hook did not stop the drivetrain | Use [`PathingCommands.pathfindToPose(...)`](../../../api-reference/java-reference/commands/pathing-commands.md) directly; it wires `controller.cancel()` and `drive.stop()` into `.whenCanceled(...)` automatically. |
| Teleop joystick fights the auto-align command | Drive default command and YAPL command do not share the same `Mechanism` requirement | Pass the exact same `Mechanism` (Commands v3) or `Subsystem` (Commands v2) into both commands. |

> **WPILib 2027 Coordinate System Transition:** YAPL currently retains native support for the legacy 2023-2026 `BLUE_WALL` coordinate system for 2026 REBUILT testing alongside `FieldCoordinateSystem.CENTER_RED`. Once the 2027 FRC game is released, all of YAPL (core library, `NavGrid`, `AllianceFlipper`, `AutoPath`, and YAPL Studio) will be updated to use the WPILib 2027 Systemcore `CENTER_RED` coordinate system (origin at field center, `+X` facing away from the Red alliance wall toward Blue) exclusively.
