# DriveInterface

**Package:** `yapl.core`\
**Javadoc:** [`DriveInterface`](https://javadocs.yassrobotics.com/yapl/yapl/core/DriveInterface.html)

Immutable Java `record` that connects any holonomic drivetrain (YAMS, YAGSL, CTRE swerve, or a custom subsystem) to YAPL command factories.

```java
import yapl.core.DriveInterface;
```

## Record components

```java
public record DriveInterface(
    Supplier<Pose2d> poseSupplier,
    Supplier<ChassisVelocities> fieldSpeedsSupplier,
    Consumer<ChassisVelocities> fieldSpeedsConsumer)
```

* **`poseSupplier`**: returns the robot's current field-relative `Pose2d`. Must not be `null`.
* **`fieldSpeedsSupplier`**: returns the robot's current field-relative `ChassisVelocities`. Must not be `null`.
* **`fieldSpeedsConsumer`**: applies commanded field-relative `ChassisVelocities` to the drivetrain. Must not be `null`.

## Methods

| Method | Returns | Description |
| --- | --- | --- |
| `stop()` | `void` | Sends zero `ChassisVelocities(0, 0, 0)` to `fieldSpeedsConsumer` |

## Example

```java
DriveInterface drive =
    new DriveInterface(
        swerve::getPose,
        swerve::getFieldVelocities,
        swerve::driveFieldRelative);
```
