---
icon: plug
description: Tell YAPL where your robot is and how to move it.
---

# Step 1: Wire Your DriveInterface

YAPL works with any swerve drive: YAMS, YAGSL, CTRE or your own. It only needs three things from it:

* where the robot is
* how fast it is moving
* a way to tell it to move

You hand those over in a [`DriveInterface`](../../../api-reference/java-reference/core/drive-interface.md).

## Words on this page

* **`Pose2d`:** the robot's position in meters, and the way it faces.
* **`ChassisVelocities`:** a speed in three parts. `vx` and `vy` are in meters per second. `omega` is the spin, in radians per second, and counterclockwise is positive.
* **Field-relative:** measured along the field. `vx` always points toward the Blue wall, whichever way the robot faces.
* **Robot-relative:** measured from the robot. `vx` always points out of the front bumper.

{% hint style="warning" %}
**YAPL uses field-relative speeds, both ways.** If you give it robot-relative methods, the robot drives off in the wrong direction as soon as it turns.
{% endhint %}

{% stepper %}
{% step %}
### Create the drive mechanism

Make a file called `DriveMechanism.java` in the `mechanisms` folder. This is a pretend swerve drive: it moves exactly as told. It lets you run the whole tutorial before your real drivetrain is ready.

```java
package first.robot.mechanisms;

import org.wpilib.command3.Mechanism;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.kinematics.ChassisVelocities;
import yapl.core.DriveInterface;

/** A pretend swerve drive for simulation. Swap it for your real drivetrain later. */
public class DriveMechanism implements Mechanism {
  private static final double LOOP_SECONDS = 0.02;

  private Pose2d pose = new Pose2d(6.3, 0.0, Rotation2d.fromDegrees(180.0));
  private ChassisVelocities fieldVelocities = new ChassisVelocities();

  private final DriveInterface yaplDrive =
      new DriveInterface(this::getPose, this::getFieldVelocities, this::driveFieldRelative);

  /** Where the robot is on the field, in meters from the center. */
  public Pose2d getPose() {
    return pose;
  }

  /** How fast the robot is moving along the field's X and Y axes. */
  public ChassisVelocities getFieldVelocities() {
    return fieldVelocities;
  }

  /** Drives at speeds measured along the field's X and Y axes. */
  public void driveFieldRelative(ChassisVelocities velocities) {
    fieldVelocities = velocities;
  }

  /** The three methods above, packed up for YAPL. */
  public DriveInterface getYaplDrive() {
    return yaplDrive;
  }

  /** Moves the pretend robot. Robot.java calls this once per loop. */
  public void updateInputs() {
    pose =
        new Pose2d(
            pose.getX() + fieldVelocities.vx * LOOP_SECONDS,
            pose.getY() + fieldVelocities.vy * LOOP_SECONDS,
            pose.getRotation().plus(new Rotation2d(fieldVelocities.omega * LOOP_SECONDS)));
  }
}
```

Two parts to notice:

* The [`DriveInterface`](../../../api-reference/java-reference/core/drive-interface.md) takes the three methods in this order: pose, field velocities, drive.
* `updateInputs()` moves the pretend robot a little each loop. You call it from `Robot.java` in step 3.

**Check it:** run `./gradlew build`. It says `BUILD SUCCESSFUL`.

If it does not:

* **`package yapl.core does not exist`:** YAPL is not installed in this project. Go back to [Install YAPL](../install-yapl.md).
* **`class DriveMechanism is public, should be declared in a file named...`:** the file name and the class name must match exactly.
{% endstep %}
{% endstepper %}

## Using Commands v2?

Write `extends SubsystemBase` instead of `implements Mechanism`, and import `org.wpilib.command2.SubsystemBase`. This tutorial's v2 code calls the class `DriveSubsystem`, in the `subsystems` folder. The rest of the class stays the same.

## Already have a swerve drive?

Finish the tutorial with the pretend drive first. Step 4 shows how to [connect your own](step-4-simulate-and-advantagescope.md#move-to-your-real-drivetrain).
