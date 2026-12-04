# `yapl.core.control`

Geometric polyline following, polar close-in alignment, coupled swerve acceleration limiting, and automatic corner handoff generation. See [How do I limit coupled swerve acceleration, cache paths, and auto-generate corner handoffs?](../../documentation/how-to/coupled-accel-and-path-cache.md).

## `PolylineFollower`

Geometric polyline follower using **t-ratio** (normalized segment progress from `0.0` to `1.0`) corner handoffs:

* `PolylineFollower.defaultSwerve()`: Baseline tuned swerve gains.
* `setPath(...)`: Loads a new waypoint polyline.
* `calculate(...)`: Computes robot-relative `ChassisVelocities` for the current tick.
* `getRemainingDistanceMeters(Translation2d currentPos)`: Exact remaining path length along the polyline (used to gate close-in alignment).
* `getLastCrossTrackErrorMeters()` / `getLastCommandedVelocities()` / `getWaypoints()`.

## `PolarDriveToPose`

Precision close-in arrival controller with velocity seeding (zero braking jerk on handoff from `PolylineFollower`):

* `PolarDriveToPose(double distanceKp, double headingKp, double convergenceHoldSeconds)` / `PolarDriveToPose.defaultSwerve()`.
* `seedVelocity(ChassisVelocities currentSpeeds)`: Seeds the internal slew limiter on handoff.
* `calculate(...)` / `isArrived()` / `reset()`.

## `CoupledSwerveAccelLimiter`

Caps commanded acceleration against motor back-EMF torque taper, carpet skid (`mu * g`), center-of-gravity tilt-over, and angular acceleration limits (`GRAVITY_MPS2 = 9.80665`):

* `Config.defaultSwerve()`
* `CoupledSwerveAccelLimiter(Config config)` / `CoupledSwerveAccelLimiter(Config config, double maxAngularAccelRadPerSec2)`
* `limit(ChassisVelocities desired, double dtSeconds)`
* `reset(vx, vy)` / `reset(vx, vy, omega)`
* `setXLockDefenseActive(boolean)` / `isXLockDefenseActive()`
* `maxTiltAccelMps2()` / `maxSkidAccelMps2()` / `maxMotorForwardAccelMps2(double currentSpeedMps)`

## `AutoHandoffGenerator`

* `MIN_AUTO_RADIUS_METERS = 0.05`
* `WaypointProfile` record + `AutoHandoffGenerator.generate(...)` computing per-corner handoff radii and safe lateral corner speeds automatically.

> **WPILib 2027 Coordinate System Transition:** YAPL currently retains native support for the legacy 2023-2026 `BLUE_WALL` coordinate system for 2026 REBUILT testing alongside `FieldCoordinateSystem.CENTER_RED`. Once the 2027 FRC game is released, all of YAPL (core library, `NavGrid`, `AllianceFlipper`, `AutoPath`, and YAPL Studio) will be updated to use the WPILib 2027 Systemcore `CENTER_RED` coordinate system (origin at field center, `+X` facing away from the Red alliance wall toward Blue) exclusively.
