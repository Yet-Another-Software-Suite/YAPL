---
icon: plug
description: >-
  Wrap your swerve drivetrain in YAPL's 4-method DriveInterface using robot-relative speeds.
---

# Step 1: Wire Your DriveInterface

YAPL does not care whether your swerve uses YAMS, YAGSL, Phoenix 6, or custom WPILib code. Instead, you connect your drivetrain through a single Java record called **[`DriveInterface`](../../../api-reference/java-reference/core/README.md)**.

## Key Terms on This Page

* **`Pose2d`:** Your robot's 2D field position `(xMeters, yMeters)` and heading (`Rotation2d`), measured from the Blue alliance origin corner.
* **`ChassisVelocities`:** WPILib 2027's velocity container holding forward speed (`.vx` in m/s), left speed (`.vy` in m/s), and counterclockwise spin rate (`.omega` in rad/s).
* **Robot-relative vs. field-relative:** Robot-relative speeds are measured forward/left from the robot's own front bumper; field-relative speeds are measured along the field's X and Y axes.
* **Odometry:** Your robot's live estimated `Pose2d` computed from wheel encoders, gyro, and vision.

{% stepper %}
{% step %}
### Confirm your swerve methods

Check that your swerve drivetrain class has these three methods (names may vary slightly in your project):

* `Pose2d getPose()` returning Blue-origin field odometry.
* `ChassisVelocities getRobotRelativeVelocities()` returning measured **robot-relative** speeds.
* `void driveRobotRelative(ChassisVelocities speeds)` commanding **robot-relative** speeds to the swerve modules.

**Check it:** Confirm that passing `(vx = 1.0, vy = 0.0, omega = 0.0)` into `driveRobotRelative` drives the robot straight forward along its own nose, regardless of which way the robot is facing on the field.
{% endstep %}

{% step %}
### Create your `DriveInterface`

Instantiate [`DriveInterface`](../../../api-reference/java-reference/core/README.md) once when setting up your robot in `first.robot`:

```java
package first.robot;

import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.kinematics.ChassisVelocities;
import yapl.core.DriveInterface;

public final class YaplDriveFactory {
  private YaplDriveFactory() {}

  public static DriveInterface wrap(SwerveDrive swerve) {
    return new DriveInterface(
        swerve::getPose,
        swerve::getRobotRelativeVelocities,
        swerve::driveRobotRelative);
  }
}
```

{% hint style="info" %}
[`DriveInterface.stop()`](../../../api-reference/java-reference/core/README.md) automatically sends `new ChassisVelocities(0.0, 0.0, 0.0)` to your `driveRobotRelative` consumer whenever a YAPL command finishes or is canceled.
{% endhint %}

**Check it:** Run `./gradlew compileJava`. The project compiles with zero errors and calling `driveInterface.stop()` zeroes all swerve module speeds in simulation.
{% endstep %}
{% endstepper %}

## Troubleshooting

| Symptom | Likely Cause | Fix |
| --- | --- | --- |
| Robot drives in circles or wrong heading when commanded straight | Passed a field-relative drive method instead of robot-relative | Wire `driveRobotRelative` (convert field-relative speeds to robot-relative inside your swerve class only for driver joystick control). |
| `NullPointerException` when creating [`DriveInterface`](../../../api-reference/java-reference/core/README.md) | One of the three method references is `null` | Construct your `SwerveDrive` before calling `YaplDriveFactory.wrap(swerve)`. |

> **WPILib 2027 Coordinate System Transition:** YAPL currently retains native support for the legacy 2023-2026 `BLUE_WALL` coordinate system for 2026 REBUILT testing alongside `FieldCoordinateSystem.CENTER_RED`. Once the 2027 FRC game is released, all of YAPL (core library, `NavGrid`, `AllianceFlipper`, `AutoPath`, and YAPL Studio) will be updated to use the WPILib 2027 Systemcore `CENTER_RED` coordinate system (origin at field center, `+X` facing away from the Red alliance wall toward Blue) exclusively.
