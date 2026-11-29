# `yapl.core.control`

Public API types in `yapl.core.control` (4 types).

## `AutoHandoffGenerator` (`class`)

BLine 2027-inspired joint automatic corner handoff-radius and velocity-cap generator. Computes safe intermediate waypoint handoff radii (minimum `0.05 m`) and lateral acceleration-bounded corner speeds from segment geometry and chassis acceleration limits.

**Key constructors and methods:**

- `List<WaypointProfile> generate( List<Translation2d> waypoints, double maxLinearSpeedMps, double maxLateralAccelMps2, ...`

## `CoupledSwerveAccelLimiter` (`class`)

Orbit 1690-inspired 3-axis coupled swerve acceleration limiter combining: Motor back-EMF forward acceleration taper `a_max * (1 - v / v_max)`, CG tilt-over acceleration cap `g * min(L / (2*h), W / (2*h)) * safetyFactor`, and Circular carpet friction-skid...

**Key constructors and methods:**

- `CoupledSwerveAccelLimiter(Config config)`
- `void reset(double vxMps, double vyMps)`
- `void setXLockDefenseActive(boolean active)`
- `boolean isXLockDefenseActive()`
- `double maxTiltAccelMps2()`
- `double maxSkidAccelMps2()`
- `double maxMotorForwardAccelMps2(double currentSpeedMps)`
- `ChassisVelocities limit(ChassisVelocities desired, double dtSeconds)`

## `PolarDriveToPose` (`class`)

6328/4146-inspired polar close-in aligner with continuous convergence hold timer and slew-rate linear/angular acceleration limiting.

**Key constructors and methods:**

- `PolarDriveToPose(double distanceKp, double headingKp, double convergenceHoldSeconds)`
- `PolarDriveToPose defaultSwerve()`
- `void reset()`
- `void seedVelocity(ChassisVelocities currentSpeeds)`
- `ChassisVelocities calculate( Pose2d currentPose, Pose2d goalPose, MotionConstraints constraints, double dtSeconds, Su...`
- `boolean isArrived()`

## `PolylineFollower` (`class`)

BLine-inspired geometric polyline follower with projection-based `t_ratio` handoff.

**Key constructors and methods:**

- `PolylineFollower( double translationKp, double crossTrackKp, double headingKp, double handoffRadiusMeters)`
- `PolylineFollower defaultSwerve()`
- `void setPath( List<Translation2d> waypoints, Rotation2d goalHeading, ChassisVelocities initialSpeeds)`
- `ChassisVelocities calculate( Pose2d currentPose, MotionConstraints constraints, double dtSeconds, Supplier<OptionalDo...`
- `double getRemainingDistanceMeters(Translation2d currentPos)`
- `double getLastCrossTrackErrorMeters()`
- `List<Translation2d> getWaypoints()`
