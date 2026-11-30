---
icon: arrows-turn-to-dots
description: >-
  Compare developer-intended PathPlanner, BLine, and Choreo swerve setups against YAPL-only
  and hybrid setups with live CBF obstacle avoidance and single-source config sync.
---

# How do I use PathPlanner, BLine, or Choreo with YAPL?

You do not have to choose between a visual path editor and YAPL's real-time safety layer. This guide shows three complete ways to wire a swerve drivetrain on **WPILib 2027** and **SystemCore**:

1. **Native (Developer-Intended):** How the PathPlanner, BLine, or Choreo maintainers intend you to wire their library directly to a swerve drive.
2. **YAPL-Only:** Running native YAPL with zero external pathing vendor libraries.
3. **Hybrid (Both Together):** Authoring paths in PathPlanner, BLine, or Choreo while routing velocity commands through YAPL's [`ExternalTrajectoryAdapters`](../../api-reference/packages/yapl-core-trajectory.md), [`CbfObstacleFilter`](avoid-dynamic-obstacles-cbf.md) / `AttcCbfSafetyFilter`, and single-source [`yapl.core.config`](../../api-reference/packages/yapl-core-config.md) sync.

## Before you start

If any term below is new, read its short summary first:

* **[`DriveInterface`](../tutorials/first-auto-path/step-1-drive-interface.md):** YAPL's 4-method adapter wrapping your swerve subsystem (`getPose()`, `getRobotRelativeVelocities()`, `driveRobotRelative(...)`, `stop()`).
* **[`NavGrid`](load-navgrid-json.md):** A 2D occupancy grid of static field walls and structures loaded from `navgrid.json`, inflated by your robot's bumper radius.
* **[`YaplMotionController`](../understanding/pure-fsm-and-polyline-following.md):** YAPL's finite state machine that switches cleanly between polyline cruising, polar close-in alignment, and safety clamping.
* **[`TrajectorySource`](../../api-reference/packages/yapl-core-trajectory.md):** A thin interface that lets YAPL follow any time-parameterized trajectory (Choreo, PathPlanner, or custom waypoints) without adding third-party runtime JARs to `yapl-core`.
* **[`YaplRobotPhysicalSpec`](../../api-reference/packages/yapl-core-config.md):** One Java record holding your robot's mass, MOI, wheel radius, gearing, COF, and bumper dimensions so PathPlanner and Choreo never drift out of sync.

<figure><img src="../.gitbook/assets/yapl-three-modes-comparison.png" alt="Side-by-side architecture comparing Native PathPlanner/BLine/Choreo setup, YAPL-only setup, and Hybrid setup routing external trajectories through YAPL safety filters"><figcaption><p>Pick Native for simple static autos, YAPL-Only for zero-dependency dynamic pathfinding, or Hybrid to keep your favorite GUI while adding live CBF opponent avoidance.</p></figcaption></figure>

## Which setup should my team pick?

| Setup Mode | Visual Path Editor | Dynamic On-the-Fly Pathfinding | Live CBF Opponent Avoidance | Single-Source Physics CI Guard |
| --- | --- | --- | --- | --- |
| **Native (PathPlanner / BLine / Choreo)** | Yes | PathPlanner AD* only | No | Manual sync |
| **YAPL-Only** | Optional `navgrid.json` | Yes (`BitSetThetaStar`) | Yes (`CbfObstacleFilter` / `AttcCbfSafetyFilter`) | Built in (`YaplRobotPhysicalSpec`) |
| **Hybrid (Both Together)** | Yes (keep existing GUI) | Yes (blend GUI autos + live YAPL goals) | Yes | Yes (`./gradlew checkYaplConfigSync`) |

<figure><img src="../.gitbook/assets/yapl-polyline-vs-spline-handoff.png" alt="Field plot comparing a static pre-baked spline colliding with a moving opponent against YAPL polyline t-ratio handoff and aTTC-CBF live deflection arriving cleanly at the goal pose"><figcaption><p>Why teams pair external editors with YAPL: a static spline drives blindly through a moving defender, while YAPL deflects around the opponent's aTTC-CBF reachability tube and locks onto the goal pose.</p></figcaption></figure>

---

## PathPlanner Setup (Native vs. YAPL-Only vs. Hybrid)

[PathPlanner](https://pathplanner.dev/pplib-getting-started.html) uses `AutoBuilder` and a GUI-exported `settings.json` file. In **WPILib 2027 Commands v3**, robot projects wire subsystems directly in `first.robot.Robot` (no `RobotContainer` class).

{% tabs %}
{% tab title="Native (Developer-Intended)" %}
Install PathPlannerLib from the [official PathPlanner Getting Started guide](https://pathplanner.dev/pplib-getting-started.html), then configure `AutoBuilder` inside your swerve subsystem constructor using `RobotConfig.fromGUISettings()`.

{% hint style="info" %}
PathPlanner's upstream Java examples still target **Commands v2** (`SubsystemBase` + `RobotContainer`). In Commands v3, register your swerve subsystem in `first.robot.Robot` and run the generated auto command on the v3 scheduler or use the Hybrid tab below.
{% endhint %}

```java
// Native PathPlanner swerve setup (Commands v2 developer-intended pattern)
// Source: https://pathplanner.dev/pplib-getting-started.html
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

{% tab title="YAPL-Only (Commands v3)" %}
Skip PathPlannerLib completely and drive straight from `first.robot.Robot` on **SystemCore** using `YaplCommands3` and a `NavGrid` loaded from `src/main/deploy/pathplanner/navgrid.json` (or YAPL's own JSON).

```java
// YAPL-only Commands v3 setup (first.robot, no RobotContainer)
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

**Check it:** Run simulation and open AdvantageScope. You should see the planned Theta* polyline route around static obstacles and stop cleanly within your end tolerances when the command finishes or is canceled via `.whenCanceled(...)`.
{% endtab %}

{% tab title="Hybrid (PathPlanner + YAPL)" %}
Keep PathPlanner's GUI for drawing `settings.json` and `navgrid.json`, sync your physics from Java so they never drift, and route robot velocity commands through YAPL's CBF safety filter.

<figure><img src="../.gitbook/assets/yapl-single-source-config-sync.png" alt="Pipeline from YaplRobotPhysicalSpec to PathPlannerConfigSync and ChoreoConfigSync verified by checkYaplConfigSync in CI"><figcaption><p>Define physical constants once in YaplRobotPhysicalSpec, sync settings.json and *.chor automatically, and fail CI with checkYaplConfigSync if a GUI edit drifts.</p></figcaption></figure>

{% stepper %}
{% step %}
### Sync PathPlanner settings from Java

Call `PathPlannerConfigSync.syncSettingsFile(...)` from your canonical `YaplRobotPhysicalSpec`. YAPL uses read-modify-write merging so your `pathFolders`, `autoFolders`, and `robotFeatures` are never erased.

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

Wrap your `driveRobotRelative` consumer so PathPlanner's commanded `ChassisVelocities` pass through YAPL's `AttcCbfSafetyFilter` (or `CbfObstacleFilter`) before reaching the swerve modules.

**Check it:** Place a simulated opponent in the robot's corridor in desktop sim. The robot deflects smoothly around the defender instead of colliding.
{% endstep %}
{% endstepper %}
{% endtab %}
{% endtabs %}

---

## BLine Setup (Native vs. YAPL-Only vs. Hybrid)

[BLine](https://docs.bline.run/getting-started/quick-start/) ([FRC3476/BLine-Lib-2](https://github.com/FRC3476/BLine-Lib-2)) is a rapid geometric polyline path-following suite (included in WPILib 2027's recommended pathing options). YAPL shares the same geometric polyline and t-ratio handoff philosophy while adding built-in `BitSetThetaStarPathfinder` and real-time CBF obstacle avoidance.

{% tabs %}
{% tab title="Native (Developer-Intended)" %}
Following the [official BLine First Path Tutorial](https://docs.bline.run/getting-started/quick-start/), export `src/main/deploy/autos/config.json` and `paths/first-straight.json` from BLine Web, then wire one reusable `FollowPath.Builder` using robot-relative speeds.

```java
// Native BLine-Lib swerve setup (developer-intended pattern)
// Source: https://docs.bline.run/getting-started/quick-start/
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
            new PIDController(2.0, 0.0, 0.0), // translation
            new PIDController(1.0, 0.0, 0.0), // rotation
            new PIDController(0.2, 0.0, 0.0)) // cross-track
        .withDefaultShouldFlip()
        .withTRatioBasedTranslationHandoffs(true);

Path firstStraight = new Path("first-straight");
Command firstAuto =
    pathBuilder.withPoseReset(driveSubsystem::resetPose).build(firstStraight);
// Clear withPoseReset right away so later paths do not teleport odometry.
pathBuilder.withPoseReset(ignored -> {});
```

**Check it:** Start on Blue alliance at `(1.0 m, 0.8 m, 0 deg)` at `0.5 m/s` max velocity. The robot drives straight to `(2.0 m, 0.8 m, 0 deg)` and sends zero speeds on arrival.
{% endtab %}

{% tab title="YAPL-Only (Commands v3)" %}
If you want BLine-style polyline following plus automatic obstacle avoidance in a pure WPILib 2027 Commands v3 project, pass your waypoints directly to `ExternalTrajectoryAdapters.fromPolylineWaypoints(...)` or `YaplCommands3.pathfindToPose(...)`.

```java
// YAPL-only polyline following in WPILib 2027 Commands v3 (first.robot)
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
Use **BLine Web** to visually design and simulate fast geometric paths with `AutoHandoffGenerator` corner radii, then either:

1. Pass BLine's exported waypoint poses into `ExternalTrajectoryAdapters.fromPolylineWaypoints(...)` so YAPL's `YaplMotionController`, `CoupledSwerveAccelLimiter`, and `AttcCbfSafetyFilter` execute the path on Commands v3.
2. Keep BLine's `FollowPath` command for static open-field segments and wrap its `driveRobotRelative` consumer with YAPL's `CbfObstacleFilter` so dynamic opponents still trigger live safety deflection.

**Check it:** Verify that your `DriveInterface` consumer receives **robot-relative** `ChassisVelocities` (never field-relative) in both native BLine and hybrid modes.
{% endtab %}
{% endtabs %}

---

## Choreo Setup (Native vs. YAPL-Only vs. Hybrid)

[Choreo](https://choreo.autos/choreolib/getting-started/) solves time-optimal trajectories offline using your robot's exact mass, MOI, motor curves, and bumper dimensions stored in a `.chor` file.

{% tabs %}
{% tab title="Native (Developer-Intended)" %}
Per the [official Choreo Getting Started guide](https://choreo.autos/choreolib/getting-started/), implement a `followTrajectory(SwerveSample sample)` method on your swerve drive that adds X/Y/heading PID feedback onto Choreo's feedforward velocities, then bind it to `AutoFactory`.

```java
// Native Choreo swerve setup (developer-intended pattern)
// Source: https://choreo.autos/choreolib/getting-started/
import choreo.auto.AutoFactory;
import choreo.trajectory.SwerveSample;
import org.wpilib.math.controller.PIDController;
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

// Wire once during robot init:
AutoFactory autoFactory =
    new AutoFactory(
        drive::getPose,
        drive::resetPose,
        drive::followTrajectory,
        true, // enable automatic Red alliance flipping
        drive);
```
{% endtab %}

{% tab title="YAPL-Only (Commands v3)" %}
When field targets change dynamically (such as chasing a loose game piece or rerouting around a disabled robot), use `YaplCommands3.pathfindToPose(...)` instead of pre-baking every combination in Choreo. YAPL recomputes a collision-free Theta* path in under `500 us` on SystemCore.
{% endtab %}

{% tab title="Hybrid (Choreo + YAPL)" %}
Get Choreo's time-optimal open-field trajectories **and** YAPL's zero-dependency safety + single-source `.chor` sync:

{% stepper %}
{% step %}
### Sync your `.chor` file from Java

Call `ChoreoConfigSync.syncChorFile(...)` so Choreo's `Expr` objects (`config.mass`, `config.inertia`, `config.radius`, motor-shaft `config.vmax`, and half-bumpers `front`/`back`/`side`) match `YaplRobotPhysicalSpec` automatically without erasing your Choreo `variables` or `generationFeatures`.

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

Adapt the Choreo sampler into YAPL's `TrajectorySource` and run it with `YaplCommands3.followTrajectory(...)` (or `YaplCommands2.followTrajectory(...)`).

```java
// Hybrid Choreo + YAPL Commands v3 adapter (zero Choreo dependency inside yapl-core)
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

If you have a Blue-only sampler that does not flip itself, wrap it with `ExternalTrajectoryAdapters.fromBlueOriginSampler(totalTimeSec, allianceFlipper, blueSampler)` so YAPL flips both pose and velocity for Red automatically.

**Check it:** Run the trajectory on both Blue and Red alliances in simulation and confirm AdvantageScope shows mirrored poses and active CBF velocity clamping near obstacles.
{% endstep %}
{% endstepper %}
{% endtab %}
{% endtabs %}

---

## If it did not work

| Symptom | Likely Cause | Fix |
| --- | --- | --- |
| Robot drives backward or sideways on start | Passed field-relative speeds into a robot-relative consumer | Verify `driveRobotRelative` converts field-relative commands once, never twice. |
| Red alliance auto starts on the Blue side | Double-flipping or missing alliance flip supplier | Flip in **one** place only: either inside the native library or inside `ExternalTrajectoryAdapters.fromBlueOriginSampler(...)`. |
| `checkYaplConfigSync` fails in CI | Someone edited mass, gearing, or bumpers in the PathPlanner or Choreo GUI | Update `YaplRobotPhysicalSpec` in Java and re-run `syncSettingsFile` / `syncChorFile`. |
| BLine teleports odometry mid-auto | Forgot to clear `pathBuilder.withPoseReset(...)` after the first path | Call `pathBuilder.withPoseReset(ignored -> {})` immediately after building the opening auto path. |
