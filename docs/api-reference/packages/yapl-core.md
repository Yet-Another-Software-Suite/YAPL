# `yapl.core`

Top-level motion controller, drive contract, constraints, and field coordinate utilities (`yapl-core`).

{% hint style="info" %}
**WPILib 2027 Coordinate System Transition:** YAPL supports legacy `BLUE_WALL` (2026 REBUILT testing) alongside WPILib 2027 SystemCore `CENTER_RED` via `FieldCoordinateSystem`. Once the 2027 FRC game is released, all of YAPL (`NavGrid`, `AllianceFlipper`, `YaplPath`, and YAPL Studio) will switch to `CENTER_RED` exclusively.
{% endhint %}

## `FieldCoordinateSystem`

Enum representing `CENTER_RED` (WPILib 2027 SystemCore standard) and `BLUE_WALL` (legacy 2023-2026 testing).

* `static Translation2d blueWallToCenterRed(Translation2d, double fieldLengthMeters, double fieldWidthMeters)`: Converts a legacy Blue-Wall point to 2027 Center/Red.
* `static Translation2d centerRedToBlueWall(Translation2d, double fieldLengthMeters, double fieldWidthMeters)`: Converts a 2027 Center/Red point to legacy Blue-Wall.
* `static Pose2d blueWallToCenterRed(Pose2d, double fieldLengthMeters, double fieldWidthMeters)`: Converts a legacy Blue-Wall pose to 2027 Center/Red.
* `static Pose2d centerRedToBlueWall(Pose2d, double fieldLengthMeters, double fieldWidthMeters)`: Converts a 2027 Center/Red pose to legacy Blue-Wall.
* `static ChassisVelocities rotateFieldVelocities180(ChassisVelocities)`: Rotates field-relative velocities by 180 degrees between frames.
* `Translation2d flipTranslation(Translation2d, AllianceFlipper.FlipMode, double fieldLengthMeters, double fieldWidthMeters)`: Flips a point to the opposing alliance (dimension-independent in `CENTER_RED`).
* `Rotation2d flipRotation(Rotation2d, AllianceFlipper.FlipMode)`: Flips a heading to the opposing alliance.
* `Pose2d flipPose(Pose2d, AllianceFlipper.FlipMode, double fieldLengthMeters, double fieldWidthMeters)`: Flips a pose to the opposing alliance.
* `double minX(double fieldLengthMeters)` / `double minY(double fieldWidthMeters)`: Minimum field coordinate bounds (`-L/2`, `-W/2` in `CENTER_RED`; `0`, `0` in `BLUE_WALL`).

## `YaplMotionController`

Main motion state machine combining pathfinding, trajectory following, polar close-in alignment, and CBF obstacle filtering.

* `startPathfindToPose(Pose2d blueGoalPose, MotionConstraints constraints)`: Plans and follows a live Theta* path.
* `startFollowTrajectory(TrajectorySource source, MotionConstraints constraints)`: Follows any [`YaplPath`](yapl-core-trajectory.md) or custom `TrajectorySource`.
* `ChassisVelocities update(Pose2d currentPose, double dtSeconds)`: Computes the next safe velocity command.
* `void cancel()`: Aborts the active motion cleanly.

## `DriveInterface`

Immutable 3-callback adapter connecting any swerve drive to YAPL (`poseSupplier`, `robotRelativeSpeedsSupplier`, `robotRelativeDriveConsumer`) plus `stop()`. Always expects **robot-relative** `ChassisVelocities`.

## `MotionConstraints`

Immutable record holding maximum linear velocity (`m/s`), linear acceleration (`m/s²`), angular velocity (`rad/s`), and angular acceleration (`rad/s²`).

## `AllianceFlipper`

Transforms Blue-origin field coordinates to Red alliance using `FlipMode.ROTATIONAL_180` or `FlipMode.MIRROR_X`:

* `AllianceFlipper(double fieldLengthMeters, double fieldWidthMeters, FlipMode mode)`
* `Translation2d flip(Translation2d)` / `Rotation2d flip(Rotation2d)` / `Pose2d flip(Pose2d)`
* `double getFieldLengthMeters()` / `double getFieldWidthMeters()` / `FlipMode getMode()`
