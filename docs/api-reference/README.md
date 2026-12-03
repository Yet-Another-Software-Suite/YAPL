# API Reference

Package-by-package reference for standalone **YAPL** (`v2027.1.0-alpha1`).

{% hint style="info" %}
**WPILib 2027 Coordinate System Transition:** YAPL currently supports both the legacy 2023-2026 `BLUE_WALL` coordinate system (for 2026 REBUILT testing) and the WPILib 2027 SystemCore `CENTER_RED` standard via `FieldCoordinateSystem`. Once the 2027 FRC game is released, all of YAPL (core library, `NavGrid`, `AllianceFlipper`, `YaplPath`, and YAPL Studio) will switch to `CENTER_RED` exclusively.
{% endhint %}

## Core packages (`yapl-core`)

* **[`yapl.core`](packages/yapl-core.md):** `YaplMotionController`, `DriveInterface`, `MotionConstraints`, `AllianceFlipper`, and `FieldCoordinateSystem`.
* **[`yapl.core.nav`](packages/yapl-core-nav.md):** `NavGrid`, `NavGridJsonLoader`, `BitSetThetaStarPathfinder`, `BoundedPathCache`, `DynamicPathFollower`, and `DynamicPathFollowerConfig`.
* **[`yapl.core.safety`](packages/yapl-core-safety.md):** `AttcCbfSafetyFilter` and `CbfObstacleFilter`.
* **[`yapl.core.trajectory`](packages/yapl-core-trajectory.md):** `YaplPath`, `YaplPathImporter`, `TrajectorySample`, and `TrajectorySource`.
* **[`yapl.core.config`](packages/yapl-core-config.md):** `YaplUniversalConfig`, `YaplRobotPhysicalSpec`, `YaplMotionProfile`, `YaplPidGains`, and YAGSL/YAMS/CTRE swerve hardware importers.
* **[`yapl.core.events`](packages/yapl-core-events.md):** `YaplPathEvent`, `YaplEventRegistry`, and `YaplEventTracker`.
* **[`yapl.core.control`](packages/yapl-core-control.md):** `PolylineFollower`, `PolarDriveToPose`, `AutoHandoffGenerator`, and `CoupledSwerveAccelLimiter`.
* **[`yapl.core.telemetry`](packages/yapl-core-telemetry.md):** `YaplTelemetry`.

## Command bindings (`yapl-commands3`)

* **[`yapl.commands3`](packages/yapl-commands3.md):** `YaplCommands3` and `YaplNamedCommands` for WPILib 2027 Commands v3.
