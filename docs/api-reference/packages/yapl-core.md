# `yapl.core`

Core state machine, drivetrain adapter, motion limits, and alliance coordinate flipping. See [How the Pure-FSM & Polyline Follower Work](../../documentation/understanding/pure-fsm-and-polyline-following.md).

## `YaplMotionController`

Pure **FSM** (Finite State Machine) coordinating global pathfinding, polyline cruising, close-in polar lock-in, rotation overrides, and CBF obstacle avoidance.

| Member | Signature / Values | Description |
| --- | --- | --- |
| `MotionState` | `IDLE`, `FOLLOWING_POLYLINE`, `CLOSE_IN_ALIGN`, `FINISHED`, `FAULT` | Current state of the motion controller |
| `warmup()` | `void warmup()` | Pre-warms JVM JIT compilation during robot startup |
| `startPathfindToPose(...)` | `MotionState startPathfindToPose(...)` | Plans a collision-free Theta* path to a Blue-origin goal and begins following |
| `startDriveToPose(...)` | `MotionState startDriveToPose(...)` | Drives directly to a close-in pose with `PolarDriveToPose` |
| `startFollowTrajectory(...)` | `MotionState startFollowTrajectory(...)` | Follows any [`TrajectorySource`](yapl-core-trajectory.md) |
| `update(Pose2d, double)` | `ChassisVelocities update(Pose2d currentPose, double dtSeconds)` | Runs one 20 ms tick and returns safe robot-relative speeds |
| `setRotationOverride(...)` | `void setRotationOverride(Supplier<OptionalDouble> omegaRadPerSec)` | Overrides heading rate while preserving X/Y path following |
| `clearRotationOverride()` | `void clearRotationOverride()` | Returns heading control to the path goal |
| `setDynamicObstacles(...)` | `void setDynamicObstacles(List<CircularObstacle> obstacles)` | Updates live obstacle circles for [`CbfObstacleFilter`](yapl-core-safety.md) |
| `cancel()` | `void cancel()` | Immediately halts motion and resets to safe state |
| `getState()` / `isFinished()` | `MotionState` / `boolean` | Queries active FSM state or arrival completion |
| `getActiveGoal()` / `getLastCrossTrackErrorMeters()` | `Pose2d` / `double` | Telemetry accessors for [`YaplTelemetry`](yapl-core-telemetry.md) |

## `DriveInterface`

Immutable 3-callback adapter connecting any swerve drive to YAPL (see [Step 1: Wire Your DriveInterface](../../documentation/tutorials/first-auto-path/step-1-drive-interface.md)):

* `poseSupplier`: `Supplier<Pose2d>` (Blue-origin field odometry)
* `robotRelativeSpeedsSupplier`: `Supplier<ChassisVelocities>` (measured robot-relative speeds)
* `robotRelativeDriveConsumer`: `Consumer<ChassisVelocities>` (commands robot-relative speeds)
* `stop()`: Sends zero `ChassisVelocities(0, 0, 0)` immediately.

## `MotionConstraints`

Immutable speed, acceleration, and arrival tolerance record. Use `MotionConstraints.defaultSwerve()` for safe baseline limits (`4.5 m/s`, `6.0 m/s^2`, `2*pi rad/s`, `0.05 m` / `0.05 rad` tolerances).

## `AllianceFlipper`

Transforms Blue-origin coordinates to Red alliance (see [Alliance Flipping & NavGrid Inflation](../../documentation/understanding/alliance-flipping-and-inflation.md)):

* `FlipMode`: `ROTATIONAL_180` or `MIRROR_X`
* `AllianceFlipper(double fieldLengthMeters, double fieldWidthMeters, FlipMode mode)`
* `flip(Translation2d)` / `flip(Rotation2d)` / `flip(Pose2d)`
* `getFieldLengthMeters()` / `getFieldWidthMeters()` / `getMode()`

> **WPILib 2027 Coordinate System Transition:** YAPL currently retains native support for the legacy 2023-2026 `BLUE_WALL` coordinate system for 2026 REBUILT testing alongside `FieldCoordinateSystem.CENTER_RED`. Once the 2027 FRC game is released, all of YAPL (core library, `NavGrid`, `AllianceFlipper`, `YaplPath`, and YAPL Studio) will be updated to use the WPILib 2027 Systemcore `CENTER_RED` coordinate system (origin at field center, `+X` facing away from the Red alliance wall toward Blue) exclusively.
