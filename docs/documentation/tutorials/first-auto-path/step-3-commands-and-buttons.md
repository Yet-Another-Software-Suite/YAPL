---
icon: gamepad
description: Start the path from an autonomous op mode.
---

# Step 3: Write the Command

You have a drive and a controller. Now write a command that joins them, and start it when the robot is enabled.

## Words on this page

* **Requirement:** the mechanism a command needs. Two commands can't use the same mechanism at once, so nothing fights over your drivetrain.
* [**`MotionConstraints`**](../../../api-reference/java-reference/core/motion-constraints.md): the speed limits, and how close to the goal counts as arrived.
* **Scheduler:** the part of WPILib that runs your commands every loop.

{% stepper %}
{% step %}
### Create the path command

Make `RobotPaths.java` next to `Robot.java`:

{% tabs %}
{% tab title="Commands v3" %}
```java
package first.robot;

import static org.wpilib.units.Units.MetersPerSecond;
import static org.wpilib.units.Units.MetersPerSecondPerSecond;

import first.robot.mechanisms.DriveMechanism;
import org.wpilib.command3.Command;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import yapl.commands3.PathingCommands;
import yapl.core.MotionConstraints;
import yapl.core.MotionController;

public final class RobotPaths {
  // Placeholder goal, written for the Blue alliance. YAPL flips it on Red.
  private static final Pose2d BLUE_GOAL = new Pose2d(7.0, 4.0, Rotation2d.fromDegrees(90.0));

  // Slow limits for a first run.
  private static final MotionConstraints FIRST_RUN =
      MotionConstraints.builder()
          .maxLinearVelocity(MetersPerSecond.of(1.5))
          .maxLinearAcceleration(MetersPerSecondPerSecond.of(2.0))
          .build();

  private RobotPaths() {}

  public static Command driveToGoal(MotionController controller, DriveMechanism drive) {
    return PathingCommands.pathfindToPose(
        controller, drive.getYaplDrive(), drive, BLUE_GOAL, FIRST_RUN);
  }
}
```
{% endtab %}

{% tab title="Commands v2" %}
```java
package first.robot;

import static org.wpilib.units.Units.MetersPerSecond;
import static org.wpilib.units.Units.MetersPerSecondPerSecond;

import first.robot.subsystems.DriveSubsystem;
import org.wpilib.command2.Command;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import yapl.commands2.PathingCommands;
import yapl.core.MotionConstraints;
import yapl.core.MotionController;

public final class RobotPaths {
  // Placeholder goal, written for the Blue alliance. YAPL flips it on Red.
  private static final Pose2d BLUE_GOAL = new Pose2d(7.0, 4.0, Rotation2d.fromDegrees(90.0));

  // Slow limits for a first run.
  private static final MotionConstraints FIRST_RUN =
      MotionConstraints.builder()
          .maxLinearVelocity(MetersPerSecond.of(1.5))
          .maxLinearAcceleration(MetersPerSecondPerSecond.of(2.0))
          .build();

  private RobotPaths() {}

  public static Command driveToGoal(MotionController controller, DriveSubsystem drive) {
    return PathingCommands.pathfindToPose(
        controller, drive.getYaplDrive(), drive, BLUE_GOAL, FIRST_RUN);
  }
}
```
{% endtab %}
{% endtabs %}

[`pathfindToPose`](../../../api-reference/java-reference/commands/pathing-commands.md) stops the drive when it arrives, and also when it is canceled.

**Check it:** run `./gradlew build`. It says `BUILD SUCCESSFUL`.

If it does not:

* **`incompatible types: DriveMechanism cannot be converted to Mechanism`:** the class in step 1 is missing `implements Mechanism`.
* **`package yapl.commands3 does not exist`:** you installed the Commands v2 vendordep. Use the v2 tab, or install `yapl_commands3.json` instead.
{% endstep %}

{% step %}
### Run it from an op mode

{% tabs %}
{% tab title="Commands v3" %}
Make `FirstPathAuto.java` next to `Robot.java`:

```java
package first.robot;

import org.wpilib.command3.Trigger;
import org.wpilib.driverstation.RobotState;
import org.wpilib.opmode.Autonomous;
import org.wpilib.opmode.OpMode;

@Autonomous
public class FirstPathAuto implements OpMode {
  private final Trigger enabled = new Trigger(RobotState::isEnabled);

  public FirstPathAuto(Robot robot) {
    enabled.onTrue(RobotPaths.driveToGoal(robot.controller, robot.drive));
  }
}
```

Then add the drive and controller to `Robot.java`. This is the whole file:

```java
package first.robot;

import first.robot.mechanisms.DriveMechanism;
import org.wpilib.command3.Scheduler;
import org.wpilib.framework.OpModeRobot;
import yapl.core.MotionController;

public class Robot extends OpModeRobot {
  public final DriveMechanism drive = new DriveMechanism();
  public final MotionController controller = YaplFactory.createController();

  @Override
  public void robotPeriodic() {
    drive.updateInputs();
    Scheduler.getDefault().run();
    controller.updateTelemetry();
  }
}
```

If your `Robot.java` already has code, keep it and add these lines to it.
{% endtab %}

{% tab title="Commands v2" %}
Add these two fields to `RobotContainer`:

```java
private final DriveSubsystem drive = new DriveSubsystem();
private final MotionController controller = YaplFactory.createController();
```

Give `RobotContainer` this method too:

```java
public void updateYapl() {
  drive.updateInputs();
  controller.updateTelemetry();
}
```

Then:

1. Return `RobotPaths.driveToGoal(controller, drive)` from `getAutonomousCommand()`.
2. In `Robot.java`, call `updateYapl()` on your `RobotContainer` in `robotPeriodic()`.

In step 4, enable **Autonomous**. There is no op mode called `FirstPathAuto` in this version.
{% endtab %}
{% endtabs %}

**Check it:** run `./gradlew build` again. It says `BUILD SUCCESSFUL`. The robot moves in step 4.

If it does not:

* **`controller has private access in Robot`:** the op mode reads `robot.controller` and `robot.drive`, so both fields must be `public`.
* **`cannot find symbol`:** an import is missing. Copy the `import` lines as well as the class.
{% endstep %}
{% endstepper %}

## Drive to a pose while a button is held

In teleop, bind the same command with `whileTrue`, not `onTrue`. The driver then gets control back by letting go. In the template's `ExampleTeleop.java`, that looks like this:

```java
robot.exampleController
    .faceDown()
    .whileTrue(RobotPaths.driveToGoal(robot.controller, robot.drive));
```

Your joystick driving command must require the same `DriveMechanism`. Otherwise both commands drive the robot at once.
