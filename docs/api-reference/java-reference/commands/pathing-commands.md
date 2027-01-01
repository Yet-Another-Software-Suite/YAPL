# PathingCommands

**Package:** `yapl.commands3` (Commands v3) or `yapl.commands2` (Commands v2)\
**Javadoc:** [`PathingCommands`](https://yet-another-software-suite.github.io/YAPL/javadocs/yapl/commands3/PathingCommands.html) (Commands v3), [`PathingCommands`](https://yet-another-software-suite.github.io/YAPL/javadocs/yapl/commands2/PathingCommands.html) (Commands v2)

Static factory class that wraps [MotionController](../core/motion-controller.md) and [DriveInterface](../core/drive-interface.md) into WPILib commands. Core factories appear in both modules (`Mechanism` in Commands v3, `Subsystem` in Commands v2), while `followAutoPath(...)` adds coroutine event dispatch in `yapl.commands3`.

```java
// Commands v3 (WPILib 2027)
import yapl.commands3.PathingCommands;

// Commands v2 (legacy)
// import yapl.commands2.PathingCommands;
```

## Shared command factories (Commands v3 and v2)

* **`pathfindToPose(MotionController controller, DriveInterface drive, Mechanism/Subsystem req, Pose2d blueAllianceGoal, MotionConstraints constraints)`** (`Command`): Pathfinds around [`NavGrid`](../nav/nav-grid.md) obstacles, then aligns to `blueAllianceGoal`.
* **`pathfindToFieldPose(MotionController controller, DriveInterface drive, Mechanism/Subsystem req, Pose2d fieldGoal, MotionConstraints constraints)`** (`Command`): Pathfinds around [`NavGrid`](../nav/nav-grid.md) obstacles to an exact physical field pose without alliance flipping (for Driver Station Tap-to-Go).
* **`driveToPose(MotionController controller, DriveInterface drive, Mechanism/Subsystem req, Pose2d blueAllianceGoal, MotionConstraints constraints)`** (`Command`): Drives directly to `blueAllianceGoal` with polar close-in alignment.
* **`followTrajectory(MotionController controller, DriveInterface drive, Mechanism/Subsystem req, TrajectorySource trajectory, MotionConstraints constraints)`** (`Command`): Follows a pre-generated [`AutoPath`](../trajectory/auto-path.md) or custom [`TrajectorySource`](../trajectory/trajectory-source.md).

## Autonomous path factories (Commands v3)

* **`followAutoPath(MotionController controller, DriveInterface drive, Mechanism driveMechanism, AutoPath path)`** (`Command`): Follows an [`AutoPath`](../trajectory/auto-path.md) using [`AutoPlanConfig.defaults()`](../trajectory/auto-plan-config.md).
* **`followAutoPath(MotionController controller, DriveInterface drive, Mechanism driveMechanism, AutoPath path, AutoPlanConfig config)`** (`Command`): Follows an [`AutoPath`](../trajectory/auto-path.md), fires [`EventTracker`](../events/event-tracker.md) callbacks through `config.onEvent()`, and stops at the end when `config.stopAtEnd()` is `true`.

Every command calls `drive.stop()` when it finishes. If it is canceled, it calls `controller.cancel()` first.

## Events

* A command started from an event is canceled when the path command ends.
* `atRemainingDistance` and `atPose` events compare against Blue poses, so they do not fire at the right place on Red. Use `atProgress` or `atTime` there.

## Example (Commands v3)

```java
AutoPlanConfig plan =
    AutoPlanConfig.builder()
        .withOnEvent(
            name -> NamedCommands.create(name).ifPresent(Scheduler.getDefault()::schedule))
        .withStopAtEnd(true)
        .build();

Command scoreAuto =
    PathingCommands.followAutoPath(controller, drive, driveMechanism, importedPath, plan);
```
