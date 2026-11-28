---
icon: plug
---

# Step 1: Wire Your DriveInterface

**Goal:** Teach YAPL how to read your robot's pose and send field-relative chassis velocities.

YAPL never asks you to extend a base class or swap out your swerve library. Instead, you wrap your drivetrain in one `DriveInterface` record that supplies three lambdas:

1. `poseSupplier`: your current field-relative `Pose2d` (from YAMS, YAGSL, or WPILib `SwerveDrivePoseEstimator`).
2. `fieldSpeedsSupplier`: your current field-relative `ChassisVelocities`.
3. `fieldSpeedsConsumer`: a consumer that drives your swerve at the requested field-relative `ChassisVelocities`.

{% code title="DriveSubsystem.java" %}
```java
import yapl.core.DriveInterface;

DriveInterface driveInterface = new DriveInterface(
    swerve::getPose,                // Supplier<Pose2d>
    swerve::getFieldVelocities,     // Supplier<ChassisVelocities>
    swerve::driveFieldRelative      // Consumer<ChassisVelocities>
);
```
{% endcode %}

{% hint style="tip" %}
**Field-relative, not robot-relative!** `DriveInterface` expects field-relative `ChassisVelocities` (positive `vx` toward the Red alliance wall, positive `vy` toward the left wall from Blue's perspective). Calling `driveInterface.stop()` immediately commands `(0, 0, 0)`.
{% endhint %}

## Check it

Run `./gradlew compileJava`. The project should compile with zero errors.

## If it did not work

* **Cannot resolve `yapl.core.DriveInterface`:** Confirm you installed the YAPL vendordep JSON in `vendordeps/` and reloaded Gradle.
* **Robot drives sideways or backwards later:** Verify `fieldSpeedsConsumer` accepts **field-relative** `ChassisVelocities` (positive `vx` toward the Red alliance wall), not robot-relative speeds.
