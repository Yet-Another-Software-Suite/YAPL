---
icon: arrows-turn-to-dots
description: >-
  Compare developer-intended PathPlanner, BLine, and Choreo swerve setups against YAPL-only
  and hybrid setups, with unified YaplNamedCommands mechanism triggers and troubleshooting.
---

# How do I use PathPlanner, BLine, or Choreo with YAPL?

You do not have to choose between a **GUI** (Graphical User Interface) path editor and YAPL's real-time safety layer. This guide shows three complete, self-contained ways to wire a swerve drivetrain on **WPILib 2027** and **SystemCore** (FIRST's 2027 robot controller):

1. **Native (Developer-Intended, shown first by default):** How the [PathPlanner](https://pathplanner.dev/pplib-getting-started.html), [BLine](https://docs.bline.run/getting-started/quick-start/), or [Choreo](https://choreo.autos/choreolib/getting-started/) maintainers intend you to wire their library directly to a swerve drive.
2. **YAPL-Only:** Running native YAPL with zero third-party pathing **vendor libraries** (external Java JAR packages).
3. **Hybrid (Both Together):** Authoring paths in PathPlanner, BLine, or Choreo while routing velocity commands through YAPL's [`ExternalTrajectoryAdapters`](../../api-reference/packages/yapl-core-trajectory.md), [`CbfObstacleFilter`](avoid-dynamic-obstacles-cbf.md) / `AttcCbfSafetyFilter`, single-source [`yapl.core.config`](../../api-reference/packages/yapl-core-config.md) sync, and unified `YaplNamedCommands`.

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
* **[`YaplRobotPhysicalSpec`](../../api-reference/packages/yapl-core-config.md):** One shared Java record (your single source of truth) storing your robot's mass, **MOI** (Moment of Inertia, resistance to spinning), wheel radius, gearing, **COF** (Coefficient of Friction, wheel grip on carpet), and bumper dimensions so PathPlanner and Choreo never drift out of sync in **CI** (Continuous Integration, automated GitHub build checks).
* **[`YaplUnifiedSetup`](../../api-reference/packages/yapl-core-config.md):** YAPL's universal initialization helper. Define your swerve callbacks (`SwerveBinding`) and robot physics once, then bind PathPlanner, BLine, Choreo, and YAPL together and sync deploy configs in one call.
* **[`YaplNamedCommands`](../../api-reference/packages/yapl-commands3.md) & [`YaplPathEvent`](../../api-reference/packages/yapl-core-events.md):** YAPL's unified command registry and built-in path event markers. Register each mechanism command once and reuse it across PathPlanner, BLine, Choreo, and YAPL.

<figure><img src="../.gitbook/assets/yapl-three-modes-comparison.png" alt="Side-by-side architecture comparing Native PathPlanner/BLine/Choreo setup, YAPL-only setup, and Hybrid setup routing external trajectories through YAPL safety filters"><figcaption><p>Pick Native for simple fixed autos, YAPL-Only for zero-dependency dynamic pathfinding, or Hybrid to keep your favorite visual editor while adding live CBF opponent avoidance.</p></figcaption></figure>

## Which setup should my team pick?

| Setup Mode | Visual Path Editor | Dynamic On-the-Fly Pathfinding | Live CBF Opponent Avoidance | Single-Source Physics CI Guard |
| --- | --- | --- | --- | --- |
| **Native (PathPlanner / BLine / Choreo)** | Yes | PathPlanner **AD*** (Anytime Dynamic A*) only | No | Manual sync |
| **YAPL-Only** | Optional `navgrid.json` | Yes ([BitSet Theta*](../understanding/pure-fsm-and-polyline-following.md)) | Yes ([`CbfObstacleFilter`](avoid-dynamic-obstacles-cbf.md) / `AttcCbfSafetyFilter`) | Built in ([`YaplRobotPhysicalSpec`](../../api-reference/packages/yapl-core-config.md)) |
| **Hybrid (Both Together)** | Yes (keep existing GUI) | Yes (blend GUI autos + live YAPL goals) | Yes | Yes (`./gradlew checkYaplConfigSync`) |

<figure><img src="../.gitbook/assets/yapl-polyline-vs-spline-handoff.png" alt="Field plot comparing a static pre-baked spline colliding with a moving opponent against YAPL polyline t-ratio handoff and aTTC-CBF live deflection arriving cleanly at the goal pose"><figcaption><p>Why teams pair external editors with YAPL: a static spline drives blindly through a moving defender, while YAPL deflects around the opponent's aTTC-CBF safety bubble and locks onto the goal pose.</p></figcaption></figure>

---

## Universal Config & Swerve Initialization (`YaplUnifiedSetup`)

If your team mixes more than one tool (for example, Choreo for open-field autos and YAPL for live obstacle avoidance), [`YaplUnifiedSetup`](../../api-reference/packages/yapl-core-config.md) lets you define your five swerve callbacks and robot physics **once**, sync all deploy config files in one call, and wire PathPlanner, BLine, Choreo, and YAPL from the same `SwerveBinding`:

```java
import java.nio.file.Path;
import yapl.core.config.YaplUnifiedSetup;

YaplUnifiedSetup.SwerveBinding swerveBinding =
    new YaplUnifiedSetup.SwerveBinding(
        swerve::getPose,
        swerve::resetPose,
        swerve::getRobotRelativeVelocities,
        swerve::driveRobotRelative,
        shouldFlipForRed);

YaplUnifiedSetup setup =
    new YaplUnifiedSetup(swerveBinding, myRobotSpec)
        .configurePathPlanner(s -> configureAutoBuilder(s))
        .configureBLine(s -> configureFollowPath(s))
        .configureChoreo(s -> configureAutoFactory(s))
        .configureYapl(s -> configureYaplController(s));

// Sync settings.json and *.chor from myRobotSpec in one call:
setup.syncDeployConfigs(Path.of("src/main/deploy"));
```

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
import com.pathplanner.lib.auto.PathPlannerAuto;
import com.pathplanner.lib.config.PIDConstants;
import com.pathplanner.lib.config.RobotConfig;
import com.pathplanner.lib.controllers.PPHolonomicDriveController;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj2.command.Command;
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

  public Command loadExampleAuto() {
    return new PathPlannerAuto("Example Auto");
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
Keep PathPlanner's GUI for drawing `settings.json` and `navgrid.json`, sync your robot physics from Java so they never drift, and route PathPlanner's velocity output through YAPL's [CBF safety filter](avoid-dynamic-obstacles-cbf.md).

<figure><img src="../.gitbook/assets/yapl-single-source-config-sync.png" alt="Pipeline from YaplRobotPhysicalSpec to PathPlannerConfigSync and ChoreoConfigSync verified by checkYaplConfigSync in CI"><figcaption><p>Define physical constants once in YaplRobotPhysicalSpec, sync settings.json and *.chor automatically, and fail automated CI with checkYaplConfigSync if a GUI edit drifts.</p></figcaption></figure>

{% stepper %}
{% step %}
### Sync PathPlanner settings from Java

Call [`PathPlannerConfigSync.syncSettingsFile(...)`](../../api-reference/packages/yapl-core-config.md) from your shared [`YaplRobotPhysicalSpec`](../../api-reference/packages/yapl-core-config.md). YAPL uses read-modify-write merging so your `pathFolders`, `autoFolders`, and `robotFeatures` are never erased.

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
### Wrap PathPlanner's output consumer with YAPL safety

Pass PathPlanner's commanded robot-relative speeds through [`CbfObstacleFilter`](avoid-dynamic-obstacles-cbf.md) (or `AttcCbfSafetyFilter`) before sending them to your swerve modules:

```java
import com.pathplanner.lib.auto.AutoBuilder;
import com.pathplanner.lib.config.PIDConstants;
import com.pathplanner.lib.config.RobotConfig;
import com.pathplanner.lib.controllers.PPHolonomicDriveController;
import org.wpilib.math.kinematics.ChassisVelocities;
import yapl.core.safety.CbfObstacleFilter;

AutoBuilder.configure(
    swerve::getPose,
    swerve::resetPose,
    swerve::getRobotRelativeSpeeds,
    (speeds, feedforwards) -> {
      ChassisVelocities safe =
          cbfFilter.filter(
              swerve.getPose().getTranslation(),
              new ChassisVelocities(
                  speeds.vxMetersPerSecond,
                  speeds.vyMetersPerSecond,
                  speeds.omegaRadiansPerSecond),
              liveObstaclesSupplier.get());
      swerve.driveRobotRelative(safe);
    },
    new PPHolonomicDriveController(
        new PIDConstants(5.0, 0.0, 0.0),
        new PIDConstants(5.0, 0.0, 0.0)),
    RobotConfig.fromGUISettings(),
    shouldFlipForRed,
    swerve);
```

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
Keep **BLine Web** and `FollowPath.Builder` for fast polyline path authoring while routing BLine's robot-relative output through YAPL's [`CbfObstacleFilter`](avoid-dynamic-obstacles-cbf.md) (or `AttcCbfSafetyFilter`) so moving opponents trigger live safety deflection:

```java
import edu.wpi.first.math.controller.PIDController;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.lib.BLine.FollowPath;
import frc.robot.lib.BLine.Path;
import org.wpilib.math.kinematics.ChassisVelocities;
import yapl.core.safety.CbfObstacleFilter;

FollowPath.Builder safeBLineBuilder =
    new FollowPath.Builder(
            driveSubsystem,
            driveSubsystem::getPose,
            driveSubsystem::getRobotRelativeSpeeds,
            (ChassisSpeeds rawSpeeds) -> {
              ChassisVelocities safe =
                  cbfFilter.filter(
                      driveSubsystem.getPose().getTranslation(),
                      new ChassisVelocities(
                          rawSpeeds.vxMetersPerSecond,
                          rawSpeeds.vyMetersPerSecond,
                          rawSpeeds.omegaRadiansPerSecond),
                      liveObstaclesSupplier.get());
              driveSubsystem.driveRobotRelative(safe);
            },
            new PIDController(2.0, 0.0, 0.0),
            new PIDController(1.0, 0.0, 0.0),
            new PIDController(0.2, 0.0, 0.0))
        .withDefaultShouldFlip()
        .withTRatioBasedTranslationHandoffs(true);

Path firstStraight = new Path("first-straight");
Command safeAuto =
    safeBLineBuilder.withPoseReset(driveSubsystem::resetPose).build(firstStraight);
safeBLineBuilder.withPoseReset(ignored -> {});
```

**Check it:** Confirm `driveRobotRelative` receives **robot-relative** speeds and that placing a dynamic opponent on the segment deflects the robot around the obstacle instead of driving straight through it.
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

## Running Mechanism Commands Along a Path (Unified `YaplNamedCommands`)

Autonomous routines rarely just drive; they deploy an intake, spin up a flywheel, or raise an arm **while** the swerve base is moving. With YAPL's unified **`YaplNamedCommands`** registry, you register each mechanism command **once** and automatically export it to **PathPlanner**, **BLine**, **Choreo**, and YAPL's built-in **`YaplPathEvent`** markers (with zero third-party runtime JARs inside YAPL):

<figure><img src="../.gitbook/assets/yapl-mechanism-triggers-along-path.png" alt="Timeline showing intake deploy, flywheel spin-up, arm raise, and release firing along a path, exported from YaplNamedCommands to PathPlanner, BLine, Choreo, and YAPL built-in YaplPathEvent markers"><figcaption><p>Register each mechanism action once in YaplNamedCommands, then bind all commands to PathPlanner, BLine, Choreo, or YAPL's built-in YaplPathEvent triggers.</p></figcaption></figure>

| Library | Native Registration API | Unified YAPL Export One-Liner | Trigger Basis |
| --- | --- | --- | --- |
| **[PathPlanner](https://pathplanner.dev/pplib-named-commands.html)** | `NamedCommands.registerCommand(name, cmd)` | `YaplNamedCommands.bindAllToPathPlanner(NamedCommands::registerCommand)` | GUI Event Marker position |
| **[BLine](https://docs.bline.run/concepts/event-triggers/)** | `FollowPath.registerEventTrigger(key, cmd)` | `YaplNamedCommands.bindAllToBLine(FollowPath::registerEventTrigger)` | Segment `t-ratio` (`0.0` to `1.0`) |
| **[Choreo](https://choreo.autos/choreolib/auto-factory/)** | `autoFactory.bind(name, cmd)` / `atTime(name)` | `YaplNamedCommands.bindAllToChoreo(autoFactory::bind)` | Elapsed timestamp or `atPose(...)` |
| **YAPL Built-In** | `YaplNamedCommands.register(name, factory)` | Built into `YaplNamedCommands.pathfindWithEvents(...)` | `atProgress`, `atRemainingDistance`, `atTime`, or `atPose` |

{% tabs %}
{% tab title="PathPlanner Event Markers" %}
Register every named command **before** calling `AutoBuilder.configure(...)` or constructing any `PathPlannerAuto` (see [PathPlanner Named Commands](https://pathplanner.dev/pplib-named-commands.html)):

```java
import com.pathplanner.lib.auto.NamedCommands;

NamedCommands.registerCommand("deployIntake", intake.deployAndRun());
NamedCommands.registerCommand("spinUpShooter", shooter.spinUp());
```
{% endtab %}

{% tab title="BLine Event Triggers" %}
Attach a `Path.EventTrigger(tRatio, key)` in BLine Web (or Java) and register the matching key before running the path (see [BLine Events](https://docs.bline.run/concepts/event-triggers/)):

```java
import frc.robot.lib.BLine.FollowPath;

FollowPath.registerEventTrigger("deployIntake", intake.deployAndRun());
FollowPath.registerEventTrigger("spinUpShooter", shooter.spinUp());
```
{% endtab %}

{% tab title="Choreo Event Markers" %}
Bind markers globally on `AutoFactory`, or per trajectory using `atTime(...)` / `atPose(...)` triggers (see [Choreo Auto Factory](https://choreo.autos/choreolib/auto-factory/)):

```java
autoFactory.bind("deployIntake", intake.deployAndRun());

AutoTrajectory toScore = routine.trajectory("StartToScore");
toScore.atTime("spinUpShooter").onTrue(shooter.spinUp());
toScore.atPose("raiseArm", 0.30, 0.15).onTrue(arm.raiseToScore());
```
{% endtab %}

{% tab title="YAPL Unified Setup" %}
[`YaplNamedCommands`](../../api-reference/packages/yapl-commands3.md) provides **universal binding**: register each mechanism command once during robot startup, automatically export it to PathPlanner, BLine, and Choreo, and attach [`YaplPathEvent`](../../api-reference/packages/yapl-core-events.md) markers directly to YAPL paths:

```java
package first.robot;

import java.util.List;
import org.wpilib.command3.Command;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import yapl.commands3.YaplNamedCommands;
import yapl.core.YaplMotionController;
import yapl.core.events.YaplPathEvent;

public final class AutoEventsSetup {
  private AutoEventsSetup() {}

  public static void registerAllMechanisms(Intake intake, Shooter shooter, Arm arm) {
    YaplNamedCommands.register("deployIntake", intake::deployAndRun);
    YaplNamedCommands.register("spinUpShooter", shooter::spinUp);
    YaplNamedCommands.register("raiseArm", arm::raiseToScore);

    // Universal binding: export the exact same registry to any external pather you use:
    // YaplNamedCommands.bindAllToPathPlanner(NamedCommands::registerCommand);
    // YaplNamedCommands.bindAllToBLine(FollowPath::registerEventTrigger);
    // YaplNamedCommands.bindAllToChoreo(autoFactory::bind);
  }

  public static Command scoreWithEvents(YaplMotionController controller) {
    Pose2d scoringPose = new Pose2d(5.2, 4.0, new Rotation2d());
    List<YaplPathEvent> events =
        List.of(
            YaplPathEvent.atTime(0.0, "deployIntake"),
            YaplPathEvent.atProgress(0.4, "spinUpShooter"),
            YaplPathEvent.atRemainingDistance(1.5, "raiseArm"));
    return YaplNamedCommands.pathfindWithEvents(controller, scoringPose, events);
  }
}
```

**Check it:** Slow the robot down mid-path in simulation. Confirm `"raiseArm"` waits until the robot is actually within `1.5 m` of `scoringPose` instead of firing early on a fixed timer.
{% endtab %}
{% endtabs %}

---

## Pull Your Swerve Config Once & Apply Per-Library Overrides

Instead of re-typing wheel radius, gear ratio, module locations, and limits into **PathPlanner**, **BLine**, and **Choreo**, start from [`YaplUniversalConfig`](../../api-reference/packages/yapl-core-config.md). Every builder's IDE Javadoc hover lists what it imports automatically, what you still need to supply, and which fields each tool needs - and calling `inspectCompleteness()` prints the exact checklist at runtime or in JUnit.

{% tabs %}
{% tab title="Hardcoded Java (Standalone)" %}
```java
YaplUniversalConfig config =
    YaplUniversalConfig.builder()
        .robotMassKg(58.0)
        .robotMoiKgM2(6.2)
        .driveWheelRadiusMeters(0.0508)
        .driveGearing(6.12)
        .maxDriveSpeedMps(4.8)
        .wheelCof(1.2)
        .driveMotorType("krakenX60FOC")
        .driveCurrentLimitAmps(60.0)
        .motorMaxAngularVelocityRadPerSec(500.0)
        .motorMaxTorqueNm(7.09)
        .symmetricModuleLocations(0.28, 0.28)
        .bumperSizeMeters(0.88, 0.88)
        .maxLinearVelocityMps(4.5)
        .maxLinearAccelerationMps2(10.0)
        .maxAngularVelocityDegPerSec(540.0)
        .maxAngularAccelerationDegPerSec2(720.0)
        .translationPid(5.0, 0.0, 0.0)
        .rotationPid(4.0, 0.0, 0.05)
        .crossTrackPid(0.25, 0.0, 0.0)
        .build();
```
{% endtab %}

{% tab title="Pull from YAGSL (deploy/swerve/)" %}
```java
Path deployDir = Filesystem.getDeployDirectory().toPath();
YaplUniversalConfig.Builder builder =
    YaplUniversalConfig.builderFromYagsl(deployDir.resolve("swerve"));

// Optional: print which fields were imported and what is still missing per tool
System.out.println(builder.inspectCompleteness().formatSummary());

YaplUniversalConfig config =
    builder
        .robotMassKg(58.0)
        .robotMoiKgM2(6.2)
        .maxDriveSpeedMps(4.8)
        .wheelCof(1.2)
        .motorMaxAngularVelocityRadPerSec(500.0)
        .motorMaxTorqueNm(7.09)
        .bumperSizeMeters(0.88, 0.88)
        .maxLinearVelocityMps(4.5)
        .maxLinearAccelerationMps2(10.0)
        .maxAngularVelocityDegPerSec(540.0)
        .maxAngularAccelerationDegPerSec2(720.0)
        .translationPid(5.0, 0.0, 0.0)
        .rotationPid(4.0, 0.0, 0.05)
        .crossTrackPid(0.25, 0.0, 0.0)
        .build();
```
{% endtab %}

{% tab title="Pull from YAMS Swerve" %}
```java
YaplUniversalConfig.Builder builder = YaplUniversalConfig.builderFromYams(yamsSwerveDriveConfig);
System.out.println(builder.inspectCompleteness().formatSummary());

YaplUniversalConfig config =
    builder
        .robotMassKg(58.0)
        .robotMoiKgM2(6.2)
        .wheelCof(1.2)
        .driveMotorType("vortex")
        .motorMaxAngularVelocityRadPerSec(560.0)
        .motorMaxTorqueNm(3.6)
        .bumperSizeMeters(0.88, 0.88)
        .maxLinearVelocityMps(4.5)
        .maxLinearAccelerationMps2(10.0)
        .maxAngularVelocityDegPerSec(540.0)
        .maxAngularAccelerationDegPerSec2(720.0)
        .crossTrackPid(0.25, 0.0, 0.0)
        .build();
```
{% endtab %}

{% tab title="Pull from CTRE TunerConstants" %}
```java
YaplUniversalConfig.Builder builder =
    YaplUniversalConfig.builderFromCtre(
        TunerConstants.FrontLeft,
        TunerConstants.FrontRight,
        TunerConstants.BackLeft,
        TunerConstants.BackRight);
System.out.println(builder.inspectCompleteness().formatSummary());

YaplUniversalConfig config =
    builder
        .robotMassKg(60.0)
        .robotMoiKgM2(6.5)
        .wheelCof(1.2)
        .driveMotorType("krakenX60FOC")
        .motorMaxAngularVelocityRadPerSec(500.0)
        .motorMaxTorqueNm(7.09)
        .bumperSizeMeters(0.90, 0.90)
        .maxLinearVelocityMps(4.6)
        .maxLinearAccelerationMps2(10.0)
        .maxAngularVelocityDegPerSec(540.0)
        .maxAngularAccelerationDegPerSec2(720.0)
        .translationPid(5.0, 0.0, 0.0)
        .rotationPid(4.0, 0.0, 0.05)
        .crossTrackPid(0.25, 0.0, 0.0)
        .build();
```
{% endtab %}
{% endtabs %}

### Apply Per-Library Overrides & Auto-Fix All 3 GUIs

Attach [`YaplConfigOverride`](../../api-reference/packages/yapl-core-config.md) modifiers whenever one library needs different velocity limits, acceleration caps, tolerances, or PID gains from your base robot config. [`YaplUnifiedSetup`](../../api-reference/packages/yapl-core-config.md) hands each tool its resolved [`YaplLibraryConfig`](../../api-reference/packages/yapl-core-config.md) and [`YaplConfigDriftChecker`](../../api-reference/packages/yapl-core-config.md) verifies or auto-fixes **PathPlanner** (`settings.json`), **BLine** (`autos/config.json` and `autos/project.json`), and **Choreo** (`*.chor`) against each tool's effective settings without wiping user folders, Path Groups, or variables.

```java
YaplUniversalConfig tuned =
    config
        .withPathPlannerOverride(
            YaplConfigOverride.builder()
                .scaleMaxLinearVelocity(0.80)
                .maxLinearAccelerationMps2(3.5)
                .translationPid(6.5, 0.0, 0.1)
                .build())
        .withBLineOverride(
            YaplConfigOverride.builder()
                .maxLinearVelocityMps(3.2)
                .crossTrackPid(0.4, 0.0, 0.0)
                .build());

YaplUnifiedSetup setup = new YaplUnifiedSetup(swerveBinding, tuned);
setup.configurePathPlanner((swerve, ppCfg) -> { /* ppCfg has 80% speed & kP=6.5 */ });
setup.configureBLine((swerve, blineCfg) -> { /* blineCfg has 3.2 m/s & cross-track kP=0.4 */ });

// In a local sync task or JUnit test: auto-fix any drifted GUI files in src/main/deploy
int fixedFiles = setup.syncDeployConfigs(Path.of("src/main/deploy"));
// In CI or on robot boot: verify zero drift across PathPlanner, BLine, and Choreo
YaplConfigDriftChecker.DriftReport report = setup.verifyDeployConfigs(Path.of("src/main/deploy"));
```

## Troubleshooting

| Symptom | Likely Cause | Fix |
| --- | --- | --- |
| Robot drives backward or sideways on start | Passed field-relative speeds into a robot-relative consumer (or inverted gyro sign) | Verify `driveRobotRelative` converts field-relative commands once, never twice, and confirm counterclockwise rotation increases gyro angle. |
| Robot twitches at the start of auto | Swerve wheel modules were not pointed along the opening path direction | Pre-orient swerve modules toward the first leg before enabling (or run a brief pre-match module alignment step). |
| Red alliance auto starts on the Blue side | Missing alliance flip supplier or double-flipping | Flip in **one** place only: either inside the native library or inside `ExternalTrajectoryAdapters.fromBlueOriginSampler(...)`. |
| `checkYaplConfigSync` fails in CI | Someone edited mass, gearing, or bumpers in the PathPlanner or Choreo GUI | Update [`YaplRobotPhysicalSpec`](../../api-reference/packages/yapl-core-config.md) in Java and re-run `syncSettingsFile` / `syncChorFile`. |
| Event marker never fires | Name typo, wrong capitalization, or registered after loading autos | Use `YaplNamedCommands.register(...)` at robot startup **before** `AutoBuilder.configure(...)` or building autos, and check exact spelling. |
| Mechanism stops unexpectedly mid-path | Two overlapping event commands claimed the same subsystem requirement | Split mechanism actions cleanly or use `YaplPathEvent.atRemainingDistance(...)` so the second action waits until the first finishes. |
| BLine teleports odometry mid-auto | Forgot to clear `pathBuilder.withPoseReset(...)` after the first path | Call `pathBuilder.withPoseReset(ignored -> {})` immediately after building the opening auto path. |
| Robot slows down or oscillates in a narrow gap | Obstacle inflation radius or CBF safety margin is larger than the gap width | Inspect the inflated `NavGrid` and CBF bubble in [AdvantageScope](../tutorials/first-auto-path/step-4-simulate-and-advantagescope.md) and tune margin/alpha cleanly. |
| Robot never finishes near the goal pose | End position or heading tolerance is tighter than physical swerve deadband | Relax `positionToleranceMeters` (start around `0.05 m`) and `headingToleranceRad` (start around `3 deg`), then tighten after tuning PID. |
