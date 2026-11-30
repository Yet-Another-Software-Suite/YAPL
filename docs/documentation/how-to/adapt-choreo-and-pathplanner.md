---
icon: arrows-turn-to-dots
description: >-
  Compare developer-intended PathPlanner, BLine, and Choreo swerve setups against YAPL-only
  and hybrid setups, including how each runs mechanism commands along a path.
---

# How do I use PathPlanner, BLine, or Choreo with YAPL?

You do not have to choose between a **GUI** (Graphical User Interface) path editor and YAPL's real-time safety layer. This guide shows three complete ways to wire a swerve drivetrain on **WPILib 2027** and **SystemCore** (FIRST's 2027 robot controller):

1. **Native (Developer-Intended):** How the [PathPlanner](https://pathplanner.dev/pplib-getting-started.html), [BLine](https://docs.bline.run/getting-started/quick-start/), or [Choreo](https://choreo.autos/choreolib/getting-started/) maintainers intend you to wire their library directly to a swerve drive.
2. **YAPL-Only:** Running native YAPL with zero third-party pathing **vendor libraries** (external Java JAR packages).
3. **Hybrid (Both Together):** Authoring paths in PathPlanner, BLine, or Choreo while routing velocity commands through YAPL's [`ExternalTrajectoryAdapters`](../../api-reference/packages/yapl-core-trajectory.md), [`CbfObstacleFilter`](avoid-dynamic-obstacles-cbf.md) / `AttcCbfSafetyFilter`, and single-source [`yapl.core.config`](../../api-reference/packages/yapl-core-config.md) sync.

## Before you start (Key Terms)

Every technical term used on this page is summarized below with a link to its full explanation so you can jump in from any page:

* **[`DriveInterface`](../tutorials/first-auto-path/step-1-drive-interface.md):** YAPL's 4-method adapter wrapping your swerve subsystem (`getPose()`, `getRobotRelativeVelocities()`, `driveRobotRelative(...)`, `stop()`).
* **Robot-relative vs. field-relative speeds:** Robot-relative speeds are measured forward/left from the robot's own nose; field-relative speeds are measured along the field's X/Y axes (measured from the Blue alliance corner).
* **Odometry:** The robot's live estimated field position (`Pose2d`) computed from wheel encoders, gyro heading, and vision updates.
* **PID & Feedforward:** **PID** (Proportional-Integral-Derivative) corrects position or heading error; **feedforward** predicts the velocity needed to stay on a trajectory before error builds up.
* **[`NavGrid`](load-navgrid-json.md) & [Theta*](../understanding/pure-fsm-and-polyline-following.md):** A `NavGrid` is a 2D occupancy grid of static field walls loaded from `navgrid.json` and inflated by your robot's bumper radius. **BitSet Theta*** is an any-angle grid pathfinder that finds straight, obstacle-free legs across that grid.
* **[`YaplMotionController`](../understanding/pure-fsm-and-polyline-following.md):** YAPL's **FSM** (Finite State Machine) that switches cleanly between polyline cruising, polar close-in alignment, and velocity safety clamping.
* **[t-ratio handoff](../understanding/pure-fsm-and-polyline-following.md):** A normalized progress fraction (`0.0` to `1.0`) along a straight segment that tells the robot when to start blending smoothly into the next corner.
* **[CBF & aTTC-CBF](avoid-dynamic-obstacles-cbf.md):** A **CBF** (Control Barrier Function) is a real-time velocity safety filter that smoothly deflects the robot around obstacles without stopping dead. **aTTC-CBF** (adversarial Time-to-Collision CBF) predicts a moving opponent's reachable area so your robot steers clear early.
* **[`TrajectorySource`](../../api-reference/packages/yapl-core-trajectory.md):** A thin interface that lets YAPL follow any time-parameterized trajectory (Choreo, PathPlanner, or custom waypoints) without adding third-party runtime JARs to `yapl-core`.
* **[`YaplRobotPhysicalSpec`](../../api-reference/packages/yapl-core-config.md):** One Java record storing your robot's mass, **MOI** (Moment of Inertia, resistance to spinning), wheel radius, gearing, **COF** (Coefficient of Friction, wheel grip on carpet), and bumper dimensions so PathPlanner and Choreo never drift out of sync in **CI** (Continuous Integration, automated GitHub build checks).

<figure><img src="../.gitbook/assets/yapl-three-modes-comparison.png" alt="Side-by-side architecture comparing Native PathPlanner/BLine/Choreo setup, YAPL-only setup, and Hybrid setup routing external trajectories through YAPL safety filters"><figcaption><p>Pick Native for simple fixed autos, YAPL-Only for zero-dependency dynamic pathfinding, or Hybrid to keep your favorite visual editor while adding live CBF opponent avoidance.</p></figcaption></figure>

## Which setup should my team pick?

| Setup Mode | Visual Path Editor | Dynamic On-the-Fly Pathfinding | Live CBF Opponent Avoidance | Single-Source Physics CI Guard |
| --- | --- | --- | --- | --- |
| **Native (PathPlanner / BLine / Choreo)** | Yes | PathPlanner **AD*** (Anytime Dynamic A*) only | No | Manual sync |
| **YAPL-Only** | Optional `navgrid.json` | Yes ([BitSet Theta*](../understanding/pure-fsm-and-polyline-following.md)) | Yes ([`CbfObstacleFilter`](avoid-dynamic-obstacles-cbf.md) / `AttcCbfSafetyFilter`) | Built in ([`YaplRobotPhysicalSpec`](../../api-reference/packages/yapl-core-config.md)) |
| **Hybrid (Both Together)** | Yes (keep existing GUI) | Yes (blend GUI autos + live YAPL goals) | Yes | Yes (`./gradlew checkYaplConfigSync`) |

<figure><img src="../.gitbook/assets/yapl-polyline-vs-spline-handoff.png" alt="Field plot comparing a static pre-baked spline colliding with a moving opponent against YAPL polyline t-ratio handoff and aTTC-CBF live deflection arriving cleanly at the goal pose"><figcaption><p>Why teams pair external editors with YAPL: a static spline drives blindly through a moving defender, while YAPL deflects around the opponent's aTTC-CBF safety bubble and locks onto the goal pose.</p></figcaption></figure>

---

## PathPlanner Setup

[PathPlanner](https://pathplanner.dev/pplib-getting-started.html) uses `AutoBuilder` and a GUI-exported `settings.json` file. In **WPILib 2027 Commands v3**, robot projects live in package `first.robot` and wire subsystems directly in `Robot.java` (there is no `RobotContainer` class).

{% tabs %}
{% tab title="Native PathPlanner" %}
Install PathPlannerLib from the [official PathPlanner Getting Started guide](https://pathplanner.dev/pplib-getting-started.html), then configure `AutoBuilder` inside your swerve subsystem constructor using `RobotConfig.fromGUISettings()`.

{% hint style="info" %}
PathPlanner's upstream Java examples still target **Commands v2** (`SubsystemBase` + `RobotContainer`). On a WPILib 2027 Commands v3 robot, wire your swerve subsystem in `first.robot.Robot` or use the **Hybrid (PathPlanner + YAPL)** tab.
{% endhint %}

```java
import com.pathplanner.lib.auto.AutoBuilder;
import com.pathplanner.lib.config.PIDConstants;
import com.pathplanner.lib.config.RobotConfig;
import com.pathplanner.lib.controllers.PPHolonomicDriveController;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj2.command.SubsystemBase;

public class SwerveSubsystem extends SubsystemBase {
  public SwerveSubsystem() {
    RobotConfig config;
    try {
      config = RobotConfig.fromGUISettings();
    } catch (Exception e) {
      throw new IllegalStateException("Failed to load PathPlanner settings.json", e);
    }

    AutoBuilder.configure(
        this::getPose,
        this::resetPose,
        this::getRobotRelativeSpeeds,
        (speeds, feedforwards) -> driveRobotRelative(speeds),
        new PPHolonomicDriveController(
            new PIDConstants(5.0, 0.0, 0.0),
            new PIDConstants(5.0, 0.0, 0.0)),
        config,
        () -> DriverStation.getAlliance()
            .map(a -> a == DriverStation.Alliance.Red)
            .orElse(false),
        this);
  }
}
```
{% endtab %}

{% tab title="YAPL-Only (instead of PathPlanner)" %}
Skip PathPlannerLib completely and drive straight from `first.robot` on **SystemCore** using [`YaplCommands3`](../../api-reference/packages/yapl-commands3.md) and a [`NavGrid`](load-navgrid-json.md) loaded from `src/main/deploy/pathplanner/navgrid.json` (or YAPL's own JSON).

```java
package first.robot;

import org.wpilib.command3.Command;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import yapl.commands3.YaplCommands3;
import yapl.core.YaplMotionController;

public final class AutoRoutines {
  private AutoRoutines() {}

  public static Command scoreCenterAuto(YaplMotionController controller) {
    Pose2d blueScoringPose = new Pose2d(5.2, 4.0, new Rotation2d());
    return YaplCommands3.pathfindToPose(controller, blueScoringPose);
  }
}
```

**Check it:** Run simulation and open **AdvantageScope** (WPILib's log and live-field viewer; see [Step 4: Simulate & View in AdvantageScope](../tutorials/first-auto-path/step-4-simulate-and-advantagescope.md)). Confirm the planned Theta* polyline routes around static obstacles and stops cleanly when finished or canceled via `.whenCanceled(...)`.
{% endtab %}

{% tab title="Hybrid (PathPlanner + YAPL)" %}
Keep PathPlanner's GUI for drawing `settings.json` and `navgrid.json`, sync your robot physics from Java so they never drift, and route robot velocity commands through YAPL's [CBF safety filter](avoid-dynamic-obstacles-cbf.md).

<figure><img src="../.gitbook/assets/yapl-single-source-config-sync.png" alt="Pipeline from YaplRobotPhysicalSpec to PathPlannerConfigSync and ChoreoConfigSync verified by checkYaplConfigSync in CI"><figcaption><p>Define physical constants once in YaplRobotPhysicalSpec, sync settings.json and *.chor automatically, and fail automated CI with checkYaplConfigSync if a GUI edit drifts.</p></figcaption></figure>

{% stepper %}
{% step %}
### Sync PathPlanner settings from Java

Call [`PathPlannerConfigSync.syncSettingsFile(...)`](../../api-reference/packages/yapl-core-config.md) from your canonical [`YaplRobotPhysicalSpec`](../../api-reference/packages/yapl-core-config.md). YAPL uses read-modify-write merging so your `pathFolders`, `autoFolders`, and `robotFeatures` are never erased.

```java
import java.nio.file.Path;
import yapl.core.config.PathPlannerConfigSync;
import yapl.core.config.YaplConfigDriftChecker;
import yapl.core.config.YaplRobotPhysicalSpec;

Path settingsPath = Path.of("src/main/deploy/pathplanner/settings.json");
PathPlannerConfigSync.syncSettingsFile(settingsPath, myRobotSpec);
YaplConfigDriftChecker.assertFilesInSync(myRobotSpec, settingsPath, null);
```

**Check it:** Run `./gradlew checkYaplConfigSync`. The task passes with zero violations and your existing `pathFolders` remain untouched in `settings.json`.
{% endstep %}

{% step %}
### Route PathPlanner output through YAPL safety

Wrap your `driveRobotRelative` consumer so PathPlanner's commanded `ChassisVelocities` pass through YAPL's [`AttcCbfSafetyFilter`](../../api-reference/packages/yapl-core-safety.md) (or [`CbfObstacleFilter`](avoid-dynamic-obstacles-cbf.md)) before reaching the swerve modules.

**Check it:** Place a simulated opponent in the robot's corridor in desktop simulation. The robot deflects smoothly around the defender instead of colliding.
{% endstep %}
{% endstepper %}
{% endtab %}
{% endtabs %}

---

## BLine Setup

[BLine](https://docs.bline.run/getting-started/quick-start/) ([FRC3476/BLine-Lib-2](https://github.com/FRC3476/BLine-Lib-2)) is a rapid geometric polyline path-following suite listed alongside PathPlanner and Choreo in WPILib 2027. YAPL shares the same geometric polyline and [t-ratio handoff](../understanding/pure-fsm-and-polyline-following.md) philosophy while adding built-in BitSet Theta* pathfinding and live CBF obstacle avoidance.

{% tabs %}
{% tab title="Native BLine" %}
Following the [official BLine First Path Tutorial](https://docs.bline.run/getting-started/quick-start/), export `src/main/deploy/autos/config.json` and `paths/first-straight.json` from BLine Web, then wire one reusable `FollowPath.Builder` using robot-relative speeds.

```java
import edu.wpi.first.math.controller.PIDController;
import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.lib.BLine.FollowPath;
import frc.robot.lib.BLine.Path;

FollowPath.Builder pathBuilder =
    new FollowPath.Builder(
            driveSubsystem,
            driveSubsystem::getPose,
            driveSubsystem::getRobotRelativeSpeeds,
            driveSubsystem::driveRobotRelative,
            new PIDController(2.0, 0.0, 0.0), // translation PID
            new PIDController(1.0, 0.0, 0.0), // rotation PID
            new PIDController(0.2, 0.0, 0.0)) // cross-track PID
        .withDefaultShouldFlip()
        .withTRatioBasedTranslationHandoffs(true);

Path firstStraight = new Path("first-straight");
Command firstAuto =
    pathBuilder.withPoseReset(driveSubsystem::resetPose).build(firstStraight);
// Clear withPoseReset immediately so later paths do not reset odometry mid-auto.
pathBuilder.withPoseReset(ignored -> {});
```

**Check it:** Start on Blue alliance at `(1.0 m, 0.8 m, 0 deg)` at `0.5 m/s` max velocity. The robot drives straight to `(2.0 m, 0.8 m, 0 deg)` and sends zero speeds on arrival.
{% endtab %}

{% tab title="YAPL-Only (instead of BLine)" %}
To run BLine-style polyline following plus automatic obstacle avoidance with zero external pathing libraries, pass your waypoints directly to [`ExternalTrajectoryAdapters.fromPolylineWaypoints(...)`](../../api-reference/packages/yapl-core-trajectory.md).

```java
package first.robot;

import java.util.List;
import org.wpilib.command3.Command;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import yapl.commands3.YaplCommands3;
import yapl.core.YaplMotionController;
import yapl.core.trajectory.ExternalTrajectoryAdapters;
import yapl.core.trajectory.TrajectorySource;

public final class PolylineAutos {
  private PolylineAutos() {}

  public static Command runWaypointChain(YaplMotionController controller) {
    List<Pose2d> blueWaypoints = List.of(
        new Pose2d(1.0, 0.8, new Rotation2d()),
        new Pose2d(3.2, 3.5, new Rotation2d()),
        new Pose2d(5.4, 3.5, new Rotation2d()));
    TrajectorySource polyline =
        ExternalTrajectoryAdapters.fromPolylineWaypoints(blueWaypoints, 3.5);
    return YaplCommands3.followTrajectory(controller, polyline);
  }
}
```
{% endtab %}

{% tab title="Hybrid (BLine + YAPL)" %}
Use **BLine Web** to visually design and preview fast geometric paths with [`AutoHandoffGenerator`](coupled-accel-and-path-cache.md) corner radii, then choose either integration:

1. Pass BLine's exported waypoint poses into [`ExternalTrajectoryAdapters.fromPolylineWaypoints(...)`](../../api-reference/packages/yapl-core-trajectory.md) so YAPL's [`YaplMotionController`](../understanding/pure-fsm-and-polyline-following.md), [`CoupledSwerveAccelLimiter`](coupled-accel-and-path-cache.md), and [`AttcCbfSafetyFilter`](../../api-reference/packages/yapl-core-safety.md) execute the path.
2. Keep BLine's `FollowPath` command for static open-field segments and wrap its `driveRobotRelative` consumer with YAPL's [`CbfObstacleFilter`](avoid-dynamic-obstacles-cbf.md) so dynamic opponents still trigger live safety deflection.

**Check it:** Verify that your [`DriveInterface`](../tutorials/first-auto-path/step-1-drive-interface.md) consumer receives **robot-relative** `ChassisVelocities` (never field-relative) in both native BLine and hybrid modes.
{% endtab %}
{% endtabs %}

---

## Choreo Setup

[Choreo](https://choreo.autos/choreolib/getting-started/) solves time-optimal trajectories offline using your robot's exact mass, MOI, motor curves, and bumper dimensions stored in a `.chor` file (where Choreo stores each numeric parameter as an **Expr** expression object containing both a formula string and SI value).

{% tabs %}
{% tab title="Native Choreo" %}
Per the [official Choreo Getting Started guide](https://choreo.autos/choreolib/getting-started/), implement a `followTrajectory(SwerveSample sample)` method on your swerve drive that adds X, Y, and heading PID feedback onto Choreo's feedforward velocities, then wire it into `AutoFactory`.

```java
import choreo.auto.AutoFactory;
import choreo.trajectory.SwerveSample;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.kinematics.ChassisVelocities;

public void followTrajectory(SwerveSample sample) {
  Pose2d pose = getPose();
  ChassisVelocities speeds =
      new ChassisVelocities(
          sample.vx + xController.calculate(pose.getX(), sample.x),
          sample.vy + yController.calculate(pose.getY(), sample.y),
          sample.omega
              + headingController.calculate(pose.getRotation().getRadians(), sample.heading));
  driveFieldRelative(speeds);
}

AutoFactory autoFactory =
    new AutoFactory(
        drive::getPose,
        drive::resetPose,
        drive::followTrajectory,
        true, // flip trajectories automatically for Red alliance
        drive);
```
{% endtab %}

{% tab title="YAPL-Only (instead of Choreo)" %}
When field targets change dynamically (such as chasing a loose game piece or rerouting around a stalled robot), chain [`YaplCommands3.pathfindToPose(...)`](../../api-reference/packages/yapl-commands3.md) goals instead of pre-solving every combination offline. YAPL recomputes a collision-free Theta* path in under `500 us` on SystemCore.

```java
package first.robot;

import org.wpilib.command3.Command;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import yapl.commands3.YaplCommands3;
import yapl.core.YaplMotionController;

public final class DynamicAutos {
  private DynamicAutos() {}

  public static Command scoreThenCollect(
      YaplMotionController controller, Pose2d livePiecePose) {
    Pose2d scoringPose = new Pose2d(5.2, 4.0, new Rotation2d());
    return Command.noRequirements()
        .executing(
            coroutine -> {
              coroutine.await(YaplCommands3.pathfindToPose(controller, scoringPose));
              coroutine.await(YaplCommands3.pathfindToPose(controller, livePiecePose));
            })
        .named("ScoreThenCollect");
  }
}
```

**Check it:** Move `livePiecePose` in simulation between runs. YAPL plans a fresh collision-free path every time without regenerating any offline trajectory files.
{% endtab %}

{% tab title="Hybrid (Choreo + YAPL)" %}
Get Choreo's time-optimal open-field trajectories **and** YAPL's zero-dependency safety plus single-source `.chor` sync:

{% stepper %}
{% step %}
### Sync your `.chor` file from Java

Call [`ChoreoConfigSync.syncChorFile(...)`](../../api-reference/packages/yapl-core-config.md) so Choreo's `Expr` objects (`config.mass`, `config.inertia`, `config.radius`, motor-shaft `config.vmax`, and half-bumpers `front`/`back`/`side`) match [`YaplRobotPhysicalSpec`](../../api-reference/packages/yapl-core-config.md) automatically without erasing your Choreo `variables` or `generationFeatures`.

```java
import java.nio.file.Path;
import yapl.core.config.ChoreoConfigSync;
import yapl.core.config.YaplConfigDriftChecker;

Path chorPath = Path.of("src/main/deploy/choreo/Robot2027.chor");
ChoreoConfigSync.syncChorFile(chorPath, myRobotSpec);
YaplConfigDriftChecker.assertFilesInSync(myRobotSpec, null, chorPath);
```

**Check it:** Open `Robot2027.chor` and confirm your custom Choreo variables are preserved while `config.mass` and `config.bumper` match Java.
{% endstep %}

{% step %}
### Wrap the Choreo trajectory in `ExternalTrajectoryAdapters`

Adapt the Choreo sampler into YAPL's [`TrajectorySource`](../../api-reference/packages/yapl-core-trajectory.md) and run it with [`YaplCommands3.followTrajectory(...)`](../../api-reference/packages/yapl-commands3.md) (or [`YaplCommands2.followTrajectory(...)`](../../api-reference/packages/yapl-commands2.md)).

```java
import org.wpilib.command3.Command;
import org.wpilib.math.kinematics.ChassisVelocities;
import yapl.commands3.YaplCommands3;
import yapl.core.YaplMotionController;
import yapl.core.trajectory.ExternalTrajectoryAdapters;
import yapl.core.trajectory.TrajectorySample;
import yapl.core.trajectory.TrajectorySource;

TrajectorySource choreoSource =
    ExternalTrajectoryAdapters.fromChoreoSampler(
        choreoTrajectory.getTotalTime(),
        (timeSec, flipForRed) ->
            choreoTrajectory
                .sampleAt(timeSec, flipForRed)
                .map(
                    s ->
                        new TrajectorySample(
                            s.t, s.getPose(), new ChassisVelocities(s.vx, s.vy, s.omega))));

Command followSafely = YaplCommands3.followTrajectory(controller, choreoSource);
```

If you have a Blue-only sampler that does not flip itself, wrap it with `ExternalTrajectoryAdapters.fromBlueOriginSampler(totalTimeSec, allianceFlipper, blueSampler)` so YAPL flips both pose and velocity for Red automatically (see [Alliance Flipping & NavGrid Inflation](../understanding/alliance-flipping-and-inflation.md)).

**Check it:** Run the trajectory on both Blue and Red alliances in simulation and confirm AdvantageScope shows mirrored poses and active CBF velocity clamping near obstacles.
{% endstep %}
{% endstepper %}
{% endtab %}
{% endtabs %}

---

## Running Mechanism Commands Along a Path

Autonomous routines rarely just drive; they deploy an intake, spin up a flywheel, or raise an arm **while** the swerve base is still moving. Each library triggers mechanism commands differently:

<figure><img src="../.gitbook/assets/yapl-mechanism-triggers-along-path.png" alt="Timeline showing intake deploy, flywheel spin-up, arm raise, and score firing along a path, with comparison cards for PathPlanner NamedCommands, BLine EventTrigger, Choreo atTime/bind, and YAPL Commands v3 coroutines"><figcaption><p>PathPlanner, BLine, and Choreo bind string event names from a path file to Java commands, while YAPL runs mechanism triggers directly in compiler-checked Commands v3 code.</p></figcaption></figure>

| Library | How Events Are Defined | Trigger Basis | Catch to Watch Out For |
| --- | --- | --- | --- |
| **[PathPlanner](https://pathplanner.dev/pplib-named-commands.html)** | GUI Event Markers + `NamedCommands.registerCommand(name, cmd)` | Path progress position | Must register all named commands **before** `AutoBuilder.configure(...)` or loading autos; names are case-sensitive. |
| **[BLine](https://docs.bline.run/concepts/event-triggers/)** | `Path.EventTrigger(tRatio, key)` + `FollowPath.registerEventTrigger(key, cmd)` | Segment `t-ratio` (`0.0` to `1.0`) | Watch subsystem requirement conflicts if two overlapping events claim the same mechanism. |
| **[Choreo](https://choreo.autos/choreolib/auto-factory/)** | GUI Event Markers + `autoFactory.bind(name, cmd)` or `trajectory.atTime(name)` | Exact elapsed timestamp (or `atPose(...)`) | Time-based triggers still fire even if the robot is delayed by defense; use `atPose(...)` when position matters. |
| **YAPL (Commands v3)** | Plain Java coroutine running alongside [`YaplCommands3`](../../api-reference/packages/yapl-commands3.md) | Live remaining distance or field pose | No GUI string keys to mistype; always add `.whenCanceled(...)` so mechanisms stop safely on abort. |

{% tabs %}
{% tab title="PathPlanner Event Markers" %}
Register every named command **before** calling `AutoBuilder.configure(...)` or constructing any `PathPlannerAuto` (see [PathPlanner Named Commands](https://pathplanner.dev/pplib-named-commands.html)):

```java
import com.pathplanner.lib.auto.NamedCommands;

NamedCommands.registerCommand("deployIntake", intake.deployAndRun());
NamedCommands.registerCommand("spinUpShooter", shooter.spinUpCommand());
```
{% endtab %}

{% tab title="BLine Event Triggers" %}
Attach a `Path.EventTrigger(tRatio, key)` in BLine Web (or Java) and register the matching key before running the path (see [BLine Events](https://docs.bline.run/concepts/event-triggers/)):

```java
import frc.robot.lib.BLine.FollowPath;

FollowPath.registerEventTrigger("deployIntake", intake.deployAndRun());
FollowPath.registerEventTrigger("spinUpShooter", shooter.spinUpCommand());
```
{% endtab %}

{% tab title="Choreo Event Markers" %}
Bind markers globally on `AutoFactory`, or per trajectory using `atTime(...)` / `atPose(...)` triggers (see [Choreo Auto Factory](https://choreo.autos/choreolib/auto-factory/)):

```java
// Global binding across all routines:
autoFactory.bind("deployIntake", intake.deployAndRun());

// Per-trajectory trigger inside an AutoRoutine:
AutoTrajectory toScore = routine.trajectory("StartToScore");
toScore.atTime("spinUpShooter").onTrue(shooter.spinUpCommand());
toScore.atPose("raiseArm", 0.30, 0.15).onTrue(arm.raiseToScoreCommand());
```
{% endtab %}

{% tab title="YAPL Mechanism Triggers" %}
In YAPL Commands v3, fork your path and watch live remaining path distance (or robot pose) inside a coroutine. Because it is plain Java, the compiler catches typos and mechanisms only fire when the robot physically reaches the zone (even if a defender slows you down):

```java
package first.robot;

import org.wpilib.command3.Command;
import org.wpilib.math.geometry.Pose2d;
import yapl.commands3.YaplCommands3;
import yapl.core.YaplMotionController;

public final class PathWithMechanisms {
  private PathWithMechanisms() {}

  public static Command driveAndPrepareScore(
      YaplMotionController controller,
      Pose2d scoringPose,
      Runnable startIntake,
      Runnable raiseArm,
      Runnable stopMechanisms) {
    return Command.noRequirements()
        .executing(
            coroutine -> {
              var driveTask = coroutine.fork(YaplCommands3.pathfindToPose(controller, scoringPose));
              startIntake.run();
              boolean armRaised = false;
              while (!driveTask.isDone()) {
                double remainingMeters =
                    controller.getPose().getTranslation().getDistance(scoringPose.getTranslation());
                if (!armRaised && remainingMeters < 1.5) {
                  raiseArm.run();
                  armRaised = true;
                }
                coroutine.yield();
              }
            })
        .whenCanceled(stopMechanisms)
        .named("DriveAndPrepareScore");
  }
}
```

**Check it:** Slow the robot down mid-path in simulation. Confirm `raiseArm` waits until the robot is actually within `1.5 m` of `scoringPose` instead of firing early on a fixed timer, and confirm `stopMechanisms` runs if you cancel the command early.
{% endtab %}
{% endtabs %}

---

## If it did not work

| Symptom | Likely Cause | Fix |
| --- | --- | --- |
| Robot drives backward or sideways on start | Passed field-relative speeds into a robot-relative consumer | Verify `driveRobotRelative` converts field-relative commands once, never twice. |
| Red alliance auto starts on the Blue side | Double-flipping or missing alliance flip supplier | Flip in **one** place only: either inside the native library or inside `ExternalTrajectoryAdapters.fromBlueOriginSampler(...)`. |
| `checkYaplConfigSync` fails in CI | Someone edited mass, gearing, or bumpers in the PathPlanner or Choreo GUI | Update [`YaplRobotPhysicalSpec`](../../api-reference/packages/yapl-core-config.md) in Java and re-run `syncSettingsFile` / `syncChorFile`. |
| PathPlanner or BLine event marker never fires | Name typo or command registered after loading the path/auto | Register `NamedCommands` / `FollowPath.registerEventTrigger` **before** building autos and check exact capitalization. |
| BLine teleports odometry mid-auto | Forgot to clear `pathBuilder.withPoseReset(...)` after the first path | Call `pathBuilder.withPoseReset(ignored -> {})` immediately after building the opening auto path. |
