---
icon: gamepad
---

# Step 3: Bind Commands (v3 & v2)

**Goal:** Bind a Blue-origin scoring pose to a controller button or autonomous sequence. YAPL flips the pose automatically whenever Driver Station reports Red alliance.

{% tabs %}
{% tab title="Java (Commands v3, 2027)" %}
```java
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import yapl.commands3.YaplCommands3;
import yapl.core.MotionConstraints;

Pose2d blueScoringPose = new Pose2d(3.2, 5.4, Rotation2d.fromDegrees(180));

// Pathfind around obstacles, then align cleanly to blueScoringPose
var autoScoreCmd = YaplCommands3.pathfindToPose(
    controller,
    driveInterface,
    driveMechanism,
    blueScoringPose,
    MotionConstraints.defaultSwerve()
);

// Short unobstructed close-in alignment (skips Theta* grid search)
var closeAlignCmd = YaplCommands3.driveToPose(
    controller,
    driveInterface,
    driveMechanism,
    blueScoringPose,
    MotionConstraints.defaultSwerve()
);
```
{% endtab %}

{% tab title="Java (Commands v2)" %}
```java
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import yapl.commands2.YaplCommands2;
import yapl.core.MotionConstraints;

Pose2d blueScoringPose = new Pose2d(3.2, 5.4, Rotation2d.fromDegrees(180));

Command autoScoreCmd = YaplCommands2.pathfindToPose(
    controller,
    driveInterface,
    driveSubsystem,
    blueScoringPose,
    MotionConstraints.defaultSwerve()
);

driverController.a().whileTrue(autoScoreCmd);
```
{% endtab %}
{% endtabs %}

{% hint style="warning" %}
**Why you should use `YaplCommands3` instead of a manual `try/finally`:** In WPILib 2027 Commands v3, canceling a coroutine skips Java `finally` blocks after a `yield()`. `YaplCommands3` registers `.whenCanceled(() -> { controller.cancel(); drive.stop(); })` so your robot never keeps coasting if a driver takes over!
{% endhint %}

## Check it

Build with `./gradlew build` and bind the command to a controller button in simulation. Pressing the button should change `YaplTelemetry` state from `IDLE` to `FOLLOWING_POLYLINE` or `CLOSE_IN_ALIGN`.

## If it did not work

* **Command never stops after arrival:** Confirm your pose supplier updates during `simulationPeriodic()` so distance to the goal decreases.
* **Robot keeps moving after button release:** Check that you used `YaplCommands3` (which calls `drive.stop()` inside `.whenCanceled(...)`) or `YaplCommands2`.
