# Configuration and Telemetry

Reference for YAPL's robot configuration, dynamic path follower settings, and telemetry keys.

{% hint style="info" %}
**WPILib 2027 Coordinate System Transition:** YAPL supports legacy `BLUE_WALL` (2026 REBUILT testing) alongside WPILib 2027 SystemCore `CENTER_RED` via `FieldCoordinateSystem`. Once the 2027 FRC game is released, all of YAPL (`NavGrid`, `AllianceFlipper`, `YaplPath`, and YAPL Studio) will switch to `CENTER_RED` exclusively.
{% endhint %}

## [`YaplUniversalConfig`](../../api-reference/packages/yapl-core-config.md)

Single source of truth for your robot's physical dimensions, swerve geometry, motion limits, and PID gains.

* **`builder()`:** Declare all robot physical and motion parameters directly in Java.
* **`builderFromYagsl(Path swerveDir)` (`throws IOException`):** Auto-imports module locations, wheel radius, gearing, mass, and limits from a YAGSL `deploy/swerve/` directory.
* **`builderFromYams(Object yamsSwerveDriveConfig)`:** Auto-imports swerve geometry and PID gains from YAMS.
* **`builderFromCtre(Object fl, Object fr, Object bl, Object br)`:** Auto-imports swerve module constants from CTRE Phoenix 6 `TunerConstants`.
* **`writeYaplConfig(Path outputPath)` (`throws IOException`):** Writes `deploy/yapl/yapl_config.json` for [YAPL Studio](../how-to/use-yapl-studio.md).

## [`DynamicPathFollowerConfig`](../../api-reference/packages/yapl-core-nav.md)

Controls corridor bypass locking (hysteresis so the robot doesn't wobble left/right around an obstacle), goal deceleration, and soft-yield CBF settings in [`DynamicPathFollower`](../../api-reference/packages/yapl-core-nav.md).

* **`bypassCommitSec` (default `1.6`):** Seconds to stay committed to the chosen left/right bypass side around an opponent.
* **`goalDriftReplanMeters` (default `0.85`):** Goal movement threshold that triggers a fresh Theta* replan.
* **`blockingCorridorRadiusMeters` (default `0.95`):** Corridor width checked for blocking obstacles ahead of the robot.
* **`finalSlowdownRadiusMeters` (default `0.65`) / `goalToleranceMeters` (default `0.16`):** Deceleration ramp radius and arrival tolerance.
* **`cbfObstacleRadiusMeters` (default `0.42`) / `cbfMaxClosingSpeedMps` (default `1.4`) / `cbfSlackMeters` (default `0.04`) / `enableCbfFilter` (default `true`):** Soft-yield safety filter tuning.

## [`DynamicAvoidanceConfig`](../../api-reference/packages/yapl-core-nav.md)

Controls replan rate limiting and anti-stall escape recovery when an opponent pins the robot.

* **`replanCooldownSec` (default `0.25`):** Minimum seconds between dynamic Theta* replans.
* **`stuckWindowSec` (default `0.90`) / `minProgressMeters` (default `0.35`):** Progress thresholds used to detect a pinned robot.
* **`escapeDurationSec` (default `0.75`):** Duration of the anti-stall escape maneuver.

## [`YaplTelemetry`](../../api-reference/packages/yapl-core-telemetry.md)

Publishes lightweight NetworkTables 4 and WPILOG signals for AdvantageScope via `publish(currentPose, activeGoal, state, crossTrackErrorMeters)`:

* **`YAPL/ActiveGoal`:** Active target `Pose2d`.
* **`YAPL/CrossTrackErrorMeters`:** Perpendicular distance from the planned polyline in meters.
* **`YAPL/State`:** Current `MotionState` (`IDLE`, `FOLLOWING_POLYLINE`, `CLOSE_IN_ALIGN`, `FINISHED`, `FAULT`).
