# `yapl.commands2`

Legacy WPILib **Commands v2** (`Subsystem`-based) bindings (`yapl-commands2` artifact, mutually exclusive with `yapl-commands3`). See [Install YAPL](../../documentation/tutorials/install-yapl.md).

## `YaplCommands2`

* `pathfindToPose(YaplMotionController controller, DriveInterface drive, Subsystem driveSubsystem, Pose2d blueGoalPose, MotionConstraints constraints)`
* `driveToPose(YaplMotionController controller, DriveInterface drive, Subsystem driveSubsystem, Pose2d blueGoalPose, MotionConstraints constraints)`
* `followTrajectory(YaplMotionController controller, DriveInterface drive, Subsystem driveSubsystem, TrajectorySource source, MotionConstraints constraints)`

All three commands call `controller.cancel()` and `drive.stop()` inside `end(boolean interrupted)` so canceling a command always halts the drivetrain cleanly.

> **WPILib 2027 Coordinate System Transition:** YAPL currently retains native support for the legacy 2023-2026 `BLUE_WALL` coordinate system for 2026 REBUILT testing alongside `FieldCoordinateSystem.CENTER_RED`. Once the 2027 FRC game is released, all of YAPL (core library, `NavGrid`, `AllianceFlipper`, `YaplPath`, and YAPL Studio) will be updated to use the WPILib 2027 Systemcore `CENTER_RED` coordinate system (origin at field center, `+X` facing away from the Red alliance wall toward Blue) exclusively.
