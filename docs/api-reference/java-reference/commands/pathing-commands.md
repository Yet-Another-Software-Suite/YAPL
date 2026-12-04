# PathingCommands

**Package:** `yapl.commands3` (Commands v3) or `yapl.commands2` (Commands v2)\
**Javadoc:** [`PathingCommands`](https://javadocs.yassrobotics.com/yapl/yapl/commands3/PathingCommands.html) (Commands v3), [`PathingCommands`](https://javadocs.yassrobotics.com/yapl/yapl/commands2/PathingCommands.html) (Commands v2)

Static factory class that wraps [MotionController](../core/motion-controller.md) and [DriveInterface](../core/drive-interface.md) into WPILib commands. Both command modules expose identical method names and signatures, differing only in the requirement parameter (`Mechanism` for Commands v3, `Subsystem` for Commands v2).

```java
// Commands v3 (WPILib 2027)
import yapl.commands3.PathingCommands;

// Commands v2 (legacy)
// import yapl.commands2.PathingCommands;
```

## Command factories

| Method | Returns | Description |
| --- | --- | --- |
| `pathfindToPose(MotionController controller, DriveInterface drive, Mechanism/Subsystem req, Pose2d blueOriginGoal, MotionConstraints constraints)` | `Command` | Pathfinds around `NavGrid` obstacles, then aligns to `blueOriginGoal` |
| `driveToPose(MotionController controller, DriveInterface drive, Mechanism/Subsystem req, Pose2d blueOriginGoal, MotionConstraints constraints)` | `Command` | Drives directly to `blueOriginGoal` with polar close-in alignment |
| `followTrajectory(MotionController controller, DriveInterface drive, Mechanism/Subsystem req, TrajectorySource trajectory, MotionConstraints constraints)` | `Command` | Follows a pre-generated `AutoPath` or custom `TrajectorySource` |

All three commands clamp loop `dt` to `[0.001, 0.1]` seconds, cancel the controller if interrupted, and call `drive.stop()` on completion or cancellation.

## Example (Commands v3)

```java
Command scoreAuto =
    PathingCommands.pathfindToPose(
        controller,
        drive,
        driveMechanism,
        new Pose2d(5.2, 4.0, Rotation2d.fromDegrees(180)),
        MotionConstraints.defaultSwerve());
```
