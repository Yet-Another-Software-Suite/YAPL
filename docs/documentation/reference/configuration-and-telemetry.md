# Configuration and Telemetry

Reference for YAPL's robot configuration, dynamic path follower settings, and telemetry keys.

{% hint style="info" %}
**WPILib 2027 Coordinate System Transition:** YAPL currently supports both the legacy 2023-2026 `BLUE_WALL` coordinate system (for 2026 REBUILT testing) and the WPILib 2027 SystemCore `CENTER_RED` standard via `FieldCoordinateSystem`. Once the 2027 FRC game is released, all of YAPL (core library, `NavGrid`, `AllianceFlipper`, `YaplPath`, and YAPL Studio) will switch to `CENTER_RED` exclusively.
{% endhint %}

## `YaplUniversalConfig`

Single source of truth for your robot's physical dimensions, swerve geometry, motion limits, and PID gains.

* **`builder()`:** Declare all robot physical and motion parameters directly in Java.
* **`builderFromYagsl(Path swerveDir)`:** Auto-imports module locations, wheel radius, gearing, mass, and limits from a YAGSL `deploy/swerve/` directory.
* **`builderFromYams(Object yamsSwerveDriveConfig)`:** Auto-imports swerve geometry and PID gains from YAMS.
* **`builderFromCtre(fl, fr, bl, br)`:** Auto-imports swerve module constants from CTRE Phoenix 6 `TunerConstants`.
* **`writeYaplConfig(Path outputPath)`:** Writes `deploy/yapl/yapl_config.json` for [YAPL Studio](../how-to/use-yapl-studio.md).

## `DynamicPathFollowerConfig`

Controls live replanning, goal deceleration, corridor bypass hysteresis, and anti-stall recovery in `DynamicPathFollower`.

* **`replanIntervalSec`:** Minimum interval between Theta* replans during normal driving.
* **`bypassLockDurationSec`:** Time window locking a chosen obstacle bypass side to prevent left/right oscillation.
* **`stallCheckIntervalSec` / `minStallProgressMeters`:** Thresholds that trigger an escape waypoint if an opponent pins the robot.

## `YaplTelemetry`

Publishes lightweight NetworkTables / WPILOG keys for AdvantageScope visualization without allocating garbage in the 20 ms loop:

* **`YAPL/ActivePath`:** Current planned `Pose2d[]` polyline.
* **`YAPL/GoalPose`:** Active target `Pose2d`.
* **`YAPL/State`:** Current finite-state-machine mode (`IDLE`, `FOLLOWING`, `ARRIVED`, `FAULT`).
* **`YAPL/ReplanTimeUs`:** Last Theta* replan duration in microseconds.
