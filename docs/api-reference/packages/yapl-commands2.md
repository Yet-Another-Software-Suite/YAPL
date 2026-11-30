# `yapl.commands2`

Legacy WPILib **Commands v2** (`Subsystem`-based) bindings (`yapl-commands2` artifact, mutually exclusive with `yapl-commands3`). See [Install YAPL](../../documentation/tutorials/install-yapl.md).

## `YaplCommands2`

* `pathfindToPose(YaplMotionController controller, DriveInterface drive, Subsystem driveSubsystem, Pose2d blueGoalPose, MotionConstraints constraints)`
* `driveToPose(YaplMotionController controller, DriveInterface drive, Subsystem driveSubsystem, Pose2d blueGoalPose, MotionConstraints constraints)`
* `followTrajectory(YaplMotionController controller, DriveInterface drive, Subsystem driveSubsystem, TrajectorySource source, MotionConstraints constraints)`

All three commands call `controller.cancel()` and `drive.stop()` inside `end(boolean interrupted)` so canceling a command always halts the drivetrain cleanly.
