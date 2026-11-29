# `yapl.core`

Public API types in `yapl.core` (4 types).

## `AllianceFlipper` (`class`)

Symmetric field-coordinate alliance flipper supporting 180-degree rotational, X-mirror, and Y-mirror symmetry.

**Key constructors and methods:**

- `AllianceFlipper(double fieldLengthMeters, double fieldWidthMeters, FlipMode mode)`
- `Translation2d flip(Translation2d point)`
- `Rotation2d flip(Rotation2d heading)`
- `Pose2d flip(Pose2d pose)`
- `double getFieldLengthMeters()`
- `double getFieldWidthMeters()`
- `FlipMode getMode()`

## `DriveInterface` (`record`)

Hardware-agnostic swerve/holonomic drivetrain contract plugging into YAMS, YAGSL, or custom swerve.

**Key constructors and methods:**

- `void stop()`

## `MotionConstraints` (`record`)

Immutable kinematic limits and arrival tolerances for YAPL motion tracking.

**Key constructors and methods:**

- `MotionConstraints defaultSwerve()`

## `YaplMotionController` (`class`)

Pure state-machine 3-layer motion controller (Global Pathfinder -> Geometric Polyline Follower -> Polar Close-In Aligner) plus external `TrajectorySource` tracking, CBF obstacle filtering, cross-backend rotation overrides, alliance flipping, and stall...

**Key constructors and methods:**

- `YaplMotionController( Pathfinder pathfinder, PolylineFollower polylineFollower, PolarDriveToPose closeInAligner, CbfObstacleFilter cbfFilter, AllianceFlipper allianceFlipper, BooleanSupplier shouldFlipAlliance)`
- `void warmup()`
- `void setRotationOverride(Supplier<OptionalDouble> rotationOverrideRadPerSec)`
- `void clearRotationOverride()`
- `void setDynamicObstacles(List<CircularObstacle> obstacles)`
- `MotionState startPathfindToPose( Pose2d currentPose, ChassisVelocities currentFieldSpeeds, Pose2d blueOriginGoal, Mot...`
- `MotionState startDriveToPose( Pose2d currentPose, Pose2d blueOriginGoal, MotionConstraints constraints)`
- `MotionState startFollowTrajectory( Pose2d currentPose, TrajectorySource trajectory, MotionConstraints constraints)`
- `void cancel()`
- `ChassisVelocities update(Pose2d currentPose, double dtSeconds)`
- `MotionState getState()`
- `boolean isFinished()`
- `Pose2d getActiveGoal()`
- `double getLastCrossTrackErrorMeters()`
