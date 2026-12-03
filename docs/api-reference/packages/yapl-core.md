# `yapl.core`

Top-level motion controller, drive contract, constraints, and field coordinate utilities (`yapl-core`).

{% hint style="info" %}
**WPILib 2027 Coordinate System Transition:** YAPL currently supports both the legacy 2023-2026 `BLUE_WALL` coordinate system (for 2026 REBUILT testing) and the WPILib 2027 SystemCore `CENTER_RED` standard via `FieldCoordinateSystem`. Once the 2027 FRC game is released, all of YAPL (core library, `NavGrid`, `AllianceFlipper`, `YaplPath`, and YAPL Studio) will switch to `CENTER_RED` exclusively.
{% endhint %}

## `FieldCoordinateSystem`

Enum representing `CENTER_RED` (WPILib 2027 SystemCore standard) and `BLUE_WALL` (legacy 2023-2026 testing).

* `blueWallToCenterRed(Pose2d, double fieldLengthMeters, double fieldWidthMeters)`: Converts a legacy Blue-Wall pose into 2027 Center/Red.
* `centerRedToBlueWall(Pose2d, double fieldLengthMeters, double fieldWidthMeters)`: Converts a 2027 Center/Red pose back into legacy Blue-Wall.
* `rotateFieldVelocities180(ChassisVelocities)`: Rotates field-relative velocities by 180 degrees between the two frames.
* `flipPose(Pose2d, AllianceFlipper.FlipMode, double fieldLengthMeters, double fieldWidthMeters)`: Flips a pose to the opposing alliance (dimension-independent in `CENTER_RED`).

## `YaplMotionController`

Main motion state machine combining pathfinding, trajectory following, polar close-in alignment, and CBF obstacle filtering.

* `startPathfindToPose(Pose2d blueGoalPose, MotionConstraints constraints)`: Plans and follows a live Theta* path.
* `startFollowTrajectory(TrajectorySource source, MotionConstraints constraints)`: Follows any [`YaplPath`](yapl-core-trajectory.md) or custom `TrajectorySource`.
* `update(Pose2d currentPose, double dtSeconds)`: Computes the next safe `ChassisVelocities` command.
* `cancel()`: Aborts the active motion cleanly.

## `DriveInterface`

Minimal drivetrain adapter connecting your swerve subsystem to YAPL (`getPose()`, `driveFieldRelative(ChassisVelocities)`, `stop()`).

## `MotionConstraints`

Immutable record of linear and angular velocity and acceleration limits.

## `AllianceFlipper`

Transforms Blue-origin field coordinates to Red alliance using `FlipMode.ROTATIONAL_180` or `FlipMode.MIRROR_X`.
