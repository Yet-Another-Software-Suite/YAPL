# `yapl.core.config`

Single-source robot physical specification, swerve hardware importers (YAGSL, YAMS, CTRE), and
native `yapl_config.json` export for standalone YAPL and YAPL Studio.

## `YaplUniversalConfig`

* `builder()`: Declare drivetrain physics, motion constraints, and PID gains directly in Java.
* `builderFromYagsl(Path swerveDir)`: Auto-imports swerve geometry and physical limits from a YAGSL
  `deploy/swerve/` directory.
* `builderFromYams(Object yamsSwerveDriveConfig)`: Auto-imports swerve geometry and PID gains from
  YAMS.
* `builderFromCtre(...)`: Auto-imports swerve geometry and drive ratios from CTRE Phoenix 6
  `TunerConstants`.
* `toYaplConfigJson()` / `writeYaplConfig(Path outputPath)`: Exports `yapl_config.json` for YAPL
  Studio and runtime loading.

## Supporting Records

* `YaplRobotPhysicalSpec`: Immutable mass, MOI, wheel radius, gearing, COF, module locations, and
  bumper dimensions.
* `YaplMotionProfile`: Immutable linear/angular velocity and acceleration limits and tolerances.
* `YaplPidGains`: Immutable PID gain record (`kP`, `kI`, `kD`, `iZone`).

> **WPILib 2027 Coordinate System Transition:** YAPL currently retains native support for the legacy 2023-2026 `BLUE_WALL` coordinate system for 2026 REBUILT testing alongside `FieldCoordinateSystem.CENTER_RED`. Once the 2027 FRC game is released, all of YAPL (core library, `NavGrid`, `AllianceFlipper`, `YaplPath`, and YAPL Studio) will be updated to use the WPILib 2027 Systemcore `CENTER_RED` coordinate system (origin at field center, `+X` facing away from the Red alliance wall toward Blue) exclusively.
